#!/usr/bin/env python3
"""Plot pressure-vs-force and displacement-vs-force during push-in and push-out for characterisation bags."""

from __future__ import annotations

import argparse
import csv
import math
import re
import sqlite3
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import matplotlib.pyplot as plt
import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

# Handle imports for both direct execution and module execution
try:
    from pump_control.motor_utils import steps_to_mm
except ModuleNotFoundError:
    # When running directly, add parent directory to path
    sys.path.insert(0, str(Path(__file__).parent.parent))
    from pump_control.motor_utils import steps_to_mm


RUN_FOLDER = None

TARGET_TOPICS = {
    "/force": "std_msgs/msg/Float32",
    "/pressure": "std_msgs/msg/Float32",
    "/motor_pos": "std_msgs/msg/Int32MultiArray",
    "/charac/phase": "std_msgs/msg/String",
}


@dataclass
class TopicSeries:
    """Time series for one topic."""

    t: np.ndarray
    v: np.ndarray


@dataclass
class BagData:
    """Decoded data for one bag plus metadata."""

    bag_dir: Path
    start_volume_ml: Optional[float]
    deflated_volume_ml: Optional[float]
    force: TopicSeries
    pressure: TopicSeries
    motor_x: TopicSeries
    phase_markers: List[Tuple[float, str]]


@dataclass
class PhaseData:
    """Interpolated phase data used for plotting and slope fitting."""

    phase_name: str
    t_rel: np.ndarray
    force: np.ndarray
    pressure: np.ndarray
    motor_x_steps: np.ndarray
    slope: Optional[float]


def parse_args() -> argparse.Namespace:
    """Parse command-line arguments."""
    parser = argparse.ArgumentParser(
        description=(
            "Create exportable subplots of Pressure (y) vs Force (x) for push-in and "
            "push-out phases for each characterisation bag volume."
        )
    )
    parser.add_argument(
        "bags_root",
        nargs="?",
        default=None,
        help="Directory containing charac_* bag folders (default: ./charac_bags if present, else current directory).",
    )
    parser.add_argument(
        "--output-base",
        default="dfdp_individual",
        help="Base output file path without extension (default: dfdp_individual).",
    )
    parser.add_argument(
        "--formats",
        nargs="+",
        default=["png", "svg"],
        help="Export formats (default: png svg).",
    )
    parser.add_argument(
        "--csv-dir",
        default="push_phase_csv",
        help="Directory to export extracted push-phase CSV data.",
    )
    parser.add_argument(
        "--movement-threshold-steps",
        type=int,
        default=2,
        help="Minimum |Δx| in steps between samples to count as motion.",
    )
    parser.add_argument(
        "--movement-gap-sec",
        type=float,
        default=0.2,
        help="Max time gap within one motion segment in seconds.",
    )
    parser.add_argument(
        "--force-smooth-window",
        type=int,
        default=5,
        help="Moving average window size for force smoothing (default: 5, use 1 for no smoothing).",
    )
    parser.add_argument(
        "--outlier-threshold",
        type=float,
        default=2.5,
        help="Z-score threshold for outlier removal (default: 2.5, use 0 to disable).",
    )
    return parser.parse_args()


def smooth_signal(data: np.ndarray, window_size: int) -> np.ndarray:
    """Apply moving average smoothing to signal."""
    if window_size <= 1:
        return data
    window = np.ones(window_size) / window_size
    return np.convolve(data, window, mode='same')


def remove_outliers(x: np.ndarray, y: np.ndarray, threshold: float) -> Tuple[np.ndarray, np.ndarray]:
    """Remove outliers from x, y data based on z-score of both x and y, plus residual-based filtering.
    
    Args:
        x: Independent variable (e.g., pressure)
        y: Dependent variable (e.g., force)
        threshold: Z-score threshold (e.g., 3.0)
    
    Returns:
        Filtered x and y arrays with outliers removed
    """
    if threshold <= 0 or len(y) < 3:
        return x, y
    
    # Step 1: Remove outliers based on z-scores of x (pressure) values
    x_mean = np.mean(x)
    x_std = np.std(x)
    
    if x_std > 0:
        z_scores_x = np.abs((x - x_mean) / x_std)
        mask_x = z_scores_x < threshold
    else:
        mask_x = np.ones(len(x), dtype=bool)
    
    # Step 2: Remove outliers based on z-scores of y (force) values
    y_mean = np.mean(y)
    y_std = np.std(y)
    
    if y_std > 0:
        z_scores_y = np.abs((y - y_mean) / y_std)
        mask_y = z_scores_y < threshold
    else:
        mask_y = np.ones(len(y), dtype=bool)
    
    # Combine masks
    mask = mask_x & mask_y
    
    x_filtered = x[mask]
    y_filtered = y[mask]
    
    # Step 3: Residual-based outlier removal (fit line and remove points far from it)
    if len(x_filtered) >= 3 and np.ptp(x_filtered) > 1e-9:
        # Fit a preliminary line
        coeffs = np.polyfit(x_filtered, y_filtered, 1)
        y_pred = coeffs[0] * x_filtered + coeffs[1]
        residuals = y_filtered - y_pred
        
        # Calculate z-scores of residuals
        res_std = np.std(residuals)
        if res_std > 0:
            z_scores_res = np.abs(residuals / res_std)
            mask_res = z_scores_res < threshold
            x_filtered = x_filtered[mask_res]
            y_filtered = y_filtered[mask_res]
    
    return x_filtered, y_filtered


def resolve_bags_root(arg_root: Optional[str]) -> Path:
    """Resolve bag root directory with sensible defaults."""
    if arg_root:
        return Path(arg_root).expanduser().resolve()

    candidates: List[Path] = []

    # First candidate: characterisation_data in current working directory
    candidates.append((Path.cwd() / "characterisation_data").resolve())

    # Parent folders (e.g. ~/ros2_ws/characterisation_data)
    for parent in Path.cwd().resolve().parents:
        candidates.append((parent / "characterisation_data").resolve())

    # Other legacy/fallback locations
    candidates.append((Path.cwd() / "charac_bags").resolve())
    candidates.append((Path(__file__).parent.parent / "characterisation_data").resolve())

    # 1) Prefer first existing directory that actually contains .db3
    for candidate in candidates:
        if candidate.exists() and candidate.is_dir() and any(candidate.rglob("*.db3")):
            return candidate

    # 2) Else return first existing directory (for clearer error message)
    for candidate in candidates:
        if candidate.exists() and candidate.is_dir():
            return candidate

    return Path.cwd().resolve()


def extract_start_volume_from_name(name: str) -> Optional[float]:
    """Extract start volume from bag name pattern ..._volX.Yml."""
    match = re.search(r"_vol([0-9]+(?:\.[0-9]+)?)ml", name)
    if not match:
        return None
    return float(match.group(1))


def find_db_files(bags_root: Path) -> List[Path]:
    """Find rosbag sqlite databases under root."""
    db_files = list(bags_root.rglob("*.db3"))
    return sorted(db_files)


def read_rosbag_db(db_path: Path, force_smooth_window: int = 1) -> Optional[BagData]:
    """Read target topics from a rosbag2 sqlite database.
    
    Args:
        db_path: Path to the .db3 file
        force_smooth_window: Moving average window size for force smoothing (1 = no smoothing)
    """
    bag_dir = db_path.parent
    bag_name = bag_dir.name

    start_volume = extract_start_volume_from_name(bag_name)
    deflated_volume = None if start_volume is None else round(start_volume - 0.1, 1)

    force_t: List[float] = []
    force_v: List[float] = []
    pressure_t: List[float] = []
    pressure_v: List[float] = []
    motor_t: List[float] = []
    motor_x: List[float] = []
    phase_markers: List[Tuple[float, str]] = []

    conn = sqlite3.connect(str(db_path))
    try:
        cursor = conn.cursor()

        topic_map: Dict[int, Tuple[str, str]] = {}
        for topic_id, name, msg_type in cursor.execute("SELECT id, name, type FROM topics"):
            topic_map[topic_id] = (name, msg_type)

        if not topic_map:
            return None

        msg_type_cache: Dict[str, type] = {}

        for timestamp_ns, topic_id, data in cursor.execute(
            "SELECT timestamp, topic_id, data FROM messages ORDER BY timestamp"
        ):
            if topic_id not in topic_map:
                continue
            topic_name, msg_type_name = topic_map[topic_id]
            if topic_name not in TARGET_TOPICS:
                continue

            if msg_type_name not in msg_type_cache:
                msg_type_cache[msg_type_name] = get_message(msg_type_name)

            msg = deserialize_message(data, msg_type_cache[msg_type_name])
            t_s = timestamp_ns * 1e-9

            if topic_name == "/force":
                force_t.append(t_s)
                force_v.append(float(msg.data))
            elif topic_name == "/pressure":
                pressure_t.append(t_s)
                pressure_v.append(float(msg.data))
            elif topic_name == "/motor_pos" and len(msg.data) >= 3:
                motor_t.append(t_s)
                motor_x.append(float(msg.data[2]))
            elif topic_name == "/charac/phase":
                phase_markers.append((t_s, str(msg.data)))

    finally:
        conn.close()

    if not force_t or not pressure_t or not motor_t:
        return None

    # Apply smoothing to force data
    force_v_array = np.array(force_v)
    if force_smooth_window > 1:
        force_v_array = smooth_signal(force_v_array, force_smooth_window)

    return BagData(
        bag_dir=bag_dir,
        start_volume_ml=start_volume,
        deflated_volume_ml=deflated_volume,
        force=TopicSeries(t=np.array(force_t), v=force_v_array),
        pressure=TopicSeries(t=np.array(pressure_t), v=np.array(pressure_v)),
        motor_x=TopicSeries(t=np.array(motor_t), v=np.array(motor_x)),
        phase_markers=phase_markers,
    )


def marker_segment(
    markers: Sequence[Tuple[float, str]], start_marker: str, end_marker: str
) -> Optional[Tuple[float, float]]:
    """Find [start, end] segment from phase marker stream."""
    start_time: Optional[float] = None
    for t_s, marker in markers:
        if marker == start_marker:
            start_time = t_s
        elif marker == end_marker and start_time is not None and t_s > start_time:
            return float(start_time), float(t_s)
    return None


def motion_segments(
    t: np.ndarray, x: np.ndarray, threshold_steps: int, gap_sec: float
) -> List[Tuple[float, float]]:
    """Detect movement segments from motor X stream as (start_time, end_time)."""
    if len(t) < 3:
        return []

    dx = np.diff(x)
    moving_idx = np.where(np.abs(dx) >= threshold_steps)[0]
    if moving_idx.size == 0:
        return []

    groups: List[List[int]] = [[int(moving_idx[0])]]
    for idx in moving_idx[1:]:
        idx = int(idx)
        prev = groups[-1][-1]
        if (idx - prev) == 1 and (t[idx] - t[prev]) <= gap_sec:
            groups[-1].append(idx)
        else:
            groups.append([idx])

    segments: List[Tuple[float, float]] = []
    for grp in groups:
        start_i = max(0, grp[0] - 1)
        end_i = min(len(t) - 1, grp[-1] + 1)
        segments.append((float(t[start_i]), float(t[end_i])))

    return segments


def build_phase_data(
    bag: BagData,
    segment: Tuple[float, float],
    phase_name: str,
) -> Optional[PhaseData]:
    """Build synchronized force/pressure/motor data within one time window."""
    t0, t1 = segment

    fmask = (bag.force.t >= t0) & (bag.force.t <= t1)
    if np.count_nonzero(fmask) < 3:
        return None

    t_force = bag.force.t[fmask]
    v_force = bag.force.v[fmask]

    p_t = bag.pressure.t
    p_v = bag.pressure.v
    m_t = bag.motor_x.t
    m_x = bag.motor_x.v

    valid_force = (t_force >= p_t[0]) & (t_force <= p_t[-1]) & (t_force >= m_t[0]) & (t_force <= m_t[-1])
    if np.count_nonzero(valid_force) < 3:
        return None

    t_common = t_force[valid_force]
    force = v_force[valid_force]
    pressure = np.interp(t_common, p_t, p_v)
    motor_x_steps = np.interp(t_common, m_t, m_x)

    slope = None
    if len(force) >= 3 and np.ptp(force) > 1e-9:
        slope = float(np.polyfit(force, pressure, 1)[0])

    return PhaseData(
        phase_name=phase_name,
        t_rel=t_common - t_common[0],
        force=force,
        pressure=pressure,
        motor_x_steps=motor_x_steps,
        slope=slope,
    )


def extract_push_phases(
    bag: BagData, threshold_steps: int, gap_sec: float
) -> Tuple[Optional[PhaseData], Optional[PhaseData]]:
    """Extract push-in and push-out phase data.

    Preferred source: explicit /charac/phase markers from characterisation node.
    Fallback: motor-X motion segment heuristic.
    """
    push_in_seg = marker_segment(bag.phase_markers, "push_in_start", "push_in_end")
    push_out_seg = marker_segment(bag.phase_markers, "push_out_start", "push_out_end")

    if push_in_seg is not None or push_out_seg is not None:
        push_in = build_phase_data(bag, push_in_seg, "push_in") if push_in_seg is not None else None
        push_out = build_phase_data(bag, push_out_seg, "push_out") if push_out_seg is not None else None
        return push_in, push_out

    segments = motion_segments(bag.motor_x.t, bag.motor_x.v, threshold_steps, gap_sec)
    if not segments:
        return None, None

    # Expected near the end: [push_in, return, push_out, return]
    if len(segments) >= 4:
        push_in_seg = segments[-4]
        push_out_seg = segments[-2]
    elif len(segments) >= 2:
        push_in_seg = segments[-2]
        push_out_seg = segments[-1]
    else:
        return None, None

    push_in = build_phase_data(bag, push_in_seg, "push_in")
    push_out = build_phase_data(bag, push_out_seg, "push_out")
    return push_in, push_out


def save_phase_csv(csv_dir: Path, bag: BagData, phases: Sequence[PhaseData]) -> None:
    """Save extracted phase data for one bag as CSV."""
    csv_dir.mkdir(parents=True, exist_ok=True)
    bag_label = bag.bag_dir.name
    out_path = csv_dir / f"{bag_label}_push_phases.csv"

    with out_path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["phase", "t_rel_s", "force", "pressure", "motor_x_steps"])
        for phase in phases:
            for t_rel, force, pressure, x_steps in zip(
                phase.t_rel, phase.force, phase.pressure, phase.motor_x_steps
            ):
                writer.writerow(
                    [
                        phase.phase_name,
                        f"{float(t_rel):.6f}",
                        f"{float(force):.9f}",
                        f"{float(pressure):.9f}",
                        f"{float(x_steps):.6f}",
                    ]
                )


# ── multi-trial averaging helpers ──────────────────────────────────────────────

_ALL_DEFLATED_VOLUMES = [round(v, 1) for v in np.arange(0.9, -0.01, -0.1)]  # 0.9 … 0.0 ml


def _is_multi_trial_root(path: Path) -> bool:
    """True if path has subdirectories that each contain at least one .db3 file."""
    subdirs = [d for d in path.iterdir() if d.is_dir()]
    if not subdirs:
        return False
    return all(any(d.rglob("*.db3")) for d in subdirs)


def _compute_slopes_for_bag(
    bag: BagData,
    threshold_steps: int,
    gap_sec: float,
    outlier_threshold: float,
) -> Tuple[Optional[float], Optional[float]]:
    """Return (transmission dF/dP, stiffness dF/dx) for one bag."""
    push_in, push_out = extract_push_phases(bag, threshold_steps=threshold_steps, gap_sec=gap_sec)
    phases = [p for p in (push_in, push_out) if p is not None]
    if not phases:
        return None, None

    combined_force    = np.concatenate([p.force         for p in phases])
    combined_pressure = np.concatenate([p.pressure      for p in phases])
    combined_steps    = np.concatenate([p.motor_x_steps for p in phases])

    p_clean, f_clean = remove_outliers(combined_pressure, combined_force, outlier_threshold)
    transmission: Optional[float] = None
    if len(p_clean) >= 3 and np.ptp(p_clean) > 1e-9:
        transmission = float(np.polyfit(p_clean, f_clean, 1)[0])

    d_mm = steps_to_mm(combined_steps)
    d_clean, f_stiff = remove_outliers(d_mm, combined_force, outlier_threshold)
    stiffness: Optional[float] = None
    if len(d_clean) >= 3 and np.ptp(d_clean) > 1e-9:
        stiffness = float(np.polyfit(d_clean, f_stiff, 1)[0])

    return transmission, stiffness


def _collect_trial_slopes(
    trial_dir: Path,
    force_smooth_window: int,
    threshold_steps: int,
    gap_sec: float,
    outlier_threshold: float,
) -> Dict[float, Tuple[Optional[float], Optional[float]]]:
    """Return {deflated_vol: (transmission, stiffness)} for all bags in one trial."""
    results: Dict[float, Tuple[Optional[float], Optional[float]]] = {}
    for db_path in sorted(trial_dir.rglob("*.db3")):
        bag = read_rosbag_db(db_path, force_smooth_window=force_smooth_window)
        if bag is None or bag.deflated_volume_ml is None:
            continue
        vol = round(float(bag.deflated_volume_ml), 1)
        results[vol] = _compute_slopes_for_bag(bag, threshold_steps, gap_sec, outlier_threshold)
    return results


def run_multi_trial_plots(root: Path, args: argparse.Namespace) -> None:
    """Collect per-trial slopes and produce averaged transmission and stiffness plots."""
    trial_dirs = sorted(d for d in root.iterdir() if d.is_dir())
    print(f"Multi-trial mode: {len(trial_dirs)} trial(s) found: {[d.name for d in trial_dirs]}")

    trial_data: Dict[str, Dict[float, Tuple[Optional[float], Optional[float]]]] = {}
    for td in trial_dirs:
        print(f"  Processing {td.name} …")
        trial_data[td.name] = _collect_trial_slopes(
            td,
            force_smooth_window=args.force_smooth_window,
            threshold_steps=args.movement_threshold_steps,
            gap_sec=args.movement_gap_sec,
            outlier_threshold=args.outlier_threshold,
        )

    trans_by_vol: Dict[float, List[float]] = {v: [] for v in _ALL_DEFLATED_VOLUMES}
    stiff_by_vol: Dict[float, List[float]] = {v: [] for v in _ALL_DEFLATED_VOLUMES}
    for results in trial_data.values():
        for vol in _ALL_DEFLATED_VOLUMES:
            if vol in results:
                t, s = results[vol]
                if t is not None:
                    trans_by_vol[vol].append(t)
                if s is not None:
                    stiff_by_vol[vol].append(s)

    def _stats(by_vol: Dict[float, List[float]]) -> Tuple[List[float], List[float], List[float]]:
        vols, means, stds = [], [], []
        for vol in _ALL_DEFLATED_VOLUMES:
            vals = by_vol[vol]
            if vals:
                vols.append(vol)
                means.append(float(np.mean(vals)))
                stds.append(float(np.std(vals, ddof=0)))
        return vols, means, stds

    t_vols, t_means, t_stds = _stats(trans_by_vol)
    s_vols, s_means, s_stds = _stats(stiff_by_vol)

    cmap = plt.get_cmap("tab10")
    trial_names = list(trial_data.keys())
    output_base = Path(args.output_base).expanduser().resolve()
    output_dir = output_base.parent
    output_dir.mkdir(parents=True, exist_ok=True)

    # ── Transmission figure ───────────────────────────────────────────────────
    fig_t, ax_t = plt.subplots(figsize=(10, 6))
    for i, name in enumerate(trial_names):
        results = trial_data[name]
        vols_i = [v for v in _ALL_DEFLATED_VOLUMES if v in results and results[v][0] is not None]
        vals_i = [results[v][0] for v in vols_i]  # type: ignore[index]
        if vols_i:
            ax_t.plot(vols_i, vals_i, "o--", color="#5b9bd5", alpha=0.7,
                      markersize=5, linewidth=1)
    if t_vols:
        t_means_arr = np.array(t_means)
        t_stds_arr  = np.array(t_stds)
        t_coeffs = np.polyfit(t_vols, t_means_arr, 2)
        t_fit_label = (f"a(V) = {t_coeffs[0]:.3f}V² + {t_coeffs[1]:.3f}V + {t_coeffs[2]:.3f}")
        ax_t.plot(t_vols, t_means_arr, "-", color="#1f6fb2", linewidth=2.5, label=t_fit_label)
        ax_t.fill_between(t_vols, t_means_arr - t_stds_arr, t_means_arr + t_stds_arr,
                          color="#aed6f1", alpha=0.5)
    ax_t.set_xlabel("Bellow Volume (ml)", fontsize=12)
    ax_t.set_ylabel("Transmission  dF/dP  (N/kPa)", fontsize=12)
    ax_t.set_title("Transmission vs Bellow Volume", fontsize=13)
    ax_t.grid(True, alpha=0.3)
    ax_t.legend(loc="best", fontsize=9)
    fig_t.tight_layout()
    for fmt in args.formats:
        out = (output_dir / "transmission").with_suffix(f".{fmt}")
        fig_t.savefig(out, dpi=200, bbox_inches="tight")
        print(f"Saved: {out}")

    # ── Stiffness figure ──────────────────────────────────────────────────────
    fig_s, ax_s = plt.subplots(figsize=(10, 6))
    for i, name in enumerate(trial_names):
        results = trial_data[name]
        vols_i = [v for v in _ALL_DEFLATED_VOLUMES if v in results and results[v][1] is not None]
        vals_i = [results[v][1] for v in vols_i]  # type: ignore[index]
        if vols_i:
            ax_s.plot(vols_i, vals_i, "o--", color="#e67e7e", alpha=0.7,
                      markersize=5, linewidth=1)
    if s_vols:
        s_means_arr = np.array(s_means)
        s_stds_arr  = np.array(s_stds)
        s_coeffs = np.polyfit(s_vols, s_means_arr, 2)
        s_fit_label = (f"K(V) = {s_coeffs[0]:.3f}V² + {s_coeffs[1]:.3f}V + {s_coeffs[2]:.3f}")
        ax_s.plot(s_vols, s_means_arr, "-", color="#c0392b", linewidth=2.5, label=s_fit_label)
        ax_s.fill_between(s_vols, s_means_arr - s_stds_arr, s_means_arr + s_stds_arr,
                          color="#f5b7b1", alpha=0.5)
    ax_s.set_xlabel("Bellow Volume (ml)", fontsize=12)
    ax_s.set_ylabel("Stiffness  dF/dx  (N/mm)", fontsize=12)
    ax_s.set_title("Stiffness vs Bellow Volume", fontsize=13)
    ax_s.grid(True, alpha=0.3)
    ax_s.legend(loc="best", fontsize=9)
    fig_s.tight_layout()
    for fmt in args.formats:
        out = (output_dir / "stiffness").with_suffix(f".{fmt}")
        fig_s.savefig(out, dpi=200, bbox_inches="tight")
        print(f"Saved: {out}")

    plt.show()


def find_run_folders(charac_data_dir: Path) -> List[Path]:
    """Find all run_* folders in characterisation_data directory."""
    if not charac_data_dir.exists() or not charac_data_dir.is_dir():
        return []
    
    run_folders = [
        d for d in charac_data_dir.iterdir() 
        if d.is_dir() and d.name.startswith("run_")
    ]
    return sorted(run_folders, reverse=True)  # Most recent first


def select_run_folder(charac_data_dir: Path) -> Optional[Path]:
    """Interactively select a run folder or use all bags if no run folders exist."""
    run_folders = find_run_folders(charac_data_dir)
    
    if not run_folders:
        print(f"No run_* folders found in {charac_data_dir}")
        print(f"Will search all bags in {charac_data_dir}")
        return None
    
    print("\nAvailable run folders:")
    print("  0. All runs (search entire characterisation_data)")
    for idx, folder in enumerate(run_folders, 1):
        # Count bags in this folder
        num_bags = len(list(folder.rglob("*.db3")))
        print(f"  {idx}. {folder.name} ({num_bags} bags)")
    
    while True:
        try:
            choice = input("\nSelect run folder (0 for all, or number): ").strip()
            choice_num = int(choice)
            
            if choice_num == 0:
                return None  # Search all
            elif 1 <= choice_num <= len(run_folders):
                return run_folders[choice_num - 1]
            else:
                print(f"Please enter a number between 0 and {len(run_folders)}")
        except ValueError:
            print("Please enter a valid number")
        except (KeyboardInterrupt, EOFError):
            print("\nCancelled.")
            raise SystemExit(0)


def main() -> None:
    """Run extraction and plotting."""
    args = parse_args()

    root = resolve_bags_root(args.bags_root)

    # Multi-trial mode: if root has subdirs that each contain bags, average across them
    if args.bags_root is not None and _is_multi_trial_root(root):
        run_multi_trial_plots(root, args)
        return

    # Check if RUN_FOLDER is configured in the script
    if RUN_FOLDER is not None:
        # Use the configured run folder
        run_path = root / RUN_FOLDER
        if not run_path.exists():
            raise SystemExit(f"Configured RUN_FOLDER not found: {run_path}")
        root = run_path
        print(f"Using configured run folder: {root}")
    # If root is characterisation_data and contains run folders, let user select
    elif args.bags_root is None:  # Only offer selection for default root
        selected_run = select_run_folder(root)
        if selected_run is not None:
            root = selected_run
            print(f"\nSearching bags in selected run: {root}")
        else:
            print(f"\nSearching ALL bags under: {root}")
    else:
        print(f"Searching bags under: {root}")
    
    db_files = find_db_files(root)
    if not db_files:
        raise SystemExit(f"No .db3 bag files found under: {root}")

    bags: List[BagData] = []
    for db in db_files:
        bag = read_rosbag_db(db, force_smooth_window=args.force_smooth_window)
        if bag is not None:
            bags.append(bag)

    if not bags:
        raise SystemExit("No usable bags found with /force, /pressure, /motor_pos.")

    target_deflated_volumes = [round(v, 1) for v in np.arange(0.9, -0.01, -0.1)]
    bag_by_deflated_volume: Dict[float, BagData] = {}
    for bag in bags:
        if bag.deflated_volume_ml is None:
            continue
        vol = round(float(bag.deflated_volume_ml), 1)
        if vol in bag_by_deflated_volume:
            prev = bag_by_deflated_volume[vol]
            # Keep the latest bag by folder name timestamp convention.
            if bag.bag_dir.name > prev.bag_dir.name:
                bag_by_deflated_volume[vol] = bag
        else:
            bag_by_deflated_volume[vol] = bag

    ordered_bags: List[Tuple[float, Optional[BagData]]] = [
        (vol, bag_by_deflated_volume.get(vol)) for vol in target_deflated_volumes
    ]

    n = len(ordered_bags)
    ncols = 3  # 3 volumes per row
    nrows = math.ceil(n / ncols)
    
    # Create two separate figures: one for transmission, one for stiffness
    fig_trans, axes_trans = plt.subplots(nrows=nrows, ncols=ncols, figsize=(6.2 * ncols, 4.8 * nrows), squeeze=False)
    fig_stiff, axes_stiff = plt.subplots(nrows=nrows, ncols=ncols, figsize=(6.2 * ncols, 4.8 * nrows), squeeze=False)

    csv_dir = Path(args.csv_dir).expanduser().resolve()
    
    # Collect gradients for summary plots
    transmission_data: List[Tuple[float, float]] = []  # (volume, dF/dP)
    stiffness_data: List[Tuple[float, float]] = []  # (volume, dF/dx)

    for idx, (deflated_vol, bag) in enumerate(ordered_bags):
        r = idx // ncols
        c = idx % ncols
        
        # Get axes for this volume
        ax_trans = axes_trans[r][c]
        ax_stiff = axes_stiff[r][c]

        if bag is None:
            # Handle missing bag for both subplots
            for ax in [ax_trans, ax_stiff]:
                ax.text(0.5, 0.5, f"No bag for {deflated_vol:.1f} ml", ha="center", va="center", transform=ax.transAxes)
                ax.set_title(f"Deflated volume {deflated_vol:.1f} ml")
                ax.grid(True, alpha=0.3)
            ax_trans.set_xlabel("Pressure (kPa)")
            ax_trans.set_ylabel("Force (N)")
            ax_stiff.set_xlabel("Displacement (mm)")
            ax_stiff.set_ylabel("Force (N)")
            continue

        push_in, push_out = extract_push_phases(
            bag, threshold_steps=args.movement_threshold_steps, gap_sec=args.movement_gap_sec
        )

        plotted_phases: List[PhaseData] = [p for p in [push_in, push_out] if p is not None]

        # --- TRANSMISSION SUBPLOT (Force vs Pressure) ---
        if plotted_phases:
            combined_force = np.concatenate([p.force for p in plotted_phases])
            combined_pressure = np.concatenate([p.pressure for p in plotted_phases])
            combined_displacement_steps = np.concatenate([p.motor_x_steps for p in plotted_phases])

            # Remove outliers based on force values (in case of pressure sensor anomalies)
            combined_pressure_clean, combined_force_clean = remove_outliers(
                combined_pressure, combined_force, args.outlier_threshold
            )
            
            # Report outlier removal
            n_removed = len(combined_force) - len(combined_force_clean)
            if n_removed > 0:
                print(f"  Volume {deflated_vol:.1f}ml: Removed {n_removed} outlier(s) from {len(combined_force)} data points")

            # Plot all data points (including any outliers) - without label to reduce legend clutter
            if len(combined_force) > len(combined_force_clean):
                ax_trans.plot(combined_pressure, combined_force, 'o', color="lightgray", markersize=1.5, alpha=0.4)
            
            # Plot cleaned data
            ax_trans.plot(combined_pressure_clean, combined_force_clean, 'o', color="tab:blue", markersize=1, label="Data")

            # One gradient for the combined trace (dF/dP) using cleaned data.
            transmission_slope: Optional[float] = None
            if len(combined_pressure_clean) >= 3 and np.ptp(combined_pressure_clean) > 1e-9:
                transmission_slope = float(np.polyfit(combined_pressure_clean, combined_force_clean, 1)[0])
                x_line = np.array([np.min(combined_pressure_clean), np.max(combined_pressure_clean)])
                y0 = float(np.mean(combined_force_clean) - transmission_slope * np.mean(combined_pressure_clean))
                ax_trans.plot(x_line, transmission_slope * x_line + y0, "--", color="tab:red", lw=1.5, label="Linear fit")
        else:
            transmission_slope = None

        # --- STIFFNESS SUBPLOT (Force vs Displacement) ---
        if plotted_phases:
            # Convert steps to mm for displacement
            combined_displacement_mm = steps_to_mm(combined_displacement_steps)
            
            # Remove outliers for stiffness data
            combined_displacement_mm_clean, combined_force_stiff_clean = remove_outliers(
                combined_displacement_mm, combined_force, args.outlier_threshold
            )
            
            # Plot displacement data
            if len(combined_force) > len(combined_force_stiff_clean):
                ax_stiff.plot(steps_to_mm(combined_displacement_steps), combined_force, 'o', 
                            color="lightgray", markersize=1.5, alpha=0.4)
            
            ax_stiff.plot(combined_displacement_mm_clean, combined_force_stiff_clean, 'o', 
                         color="tab:green", markersize=1, label="Data")
            
            # Calculate stiffness (dF/dx) using cleaned data
            stiffness_slope: Optional[float] = None
            if len(combined_displacement_mm_clean) >= 3 and np.ptp(combined_displacement_mm_clean) > 1e-9:
                stiffness_slope = float(np.polyfit(combined_displacement_mm_clean, combined_force_stiff_clean, 1)[0])
                x_line_disp = np.array([np.min(combined_displacement_mm_clean), np.max(combined_displacement_mm_clean)])
                y0_stiff = float(np.mean(combined_force_stiff_clean) - stiffness_slope * np.mean(combined_displacement_mm_clean))
                ax_stiff.plot(x_line_disp, stiffness_slope * x_line_disp + y0_stiff, "--", 
                            color="tab:red", lw=1.5, label="Linear fit")
        else:
            stiffness_slope = None
        
        if plotted_phases:
            save_phase_csv(csv_dir, bag, plotted_phases)
        else:
            ax_trans.text(0.5, 0.5, "No push phases detected", ha="center", va="center", transform=ax_trans.transAxes)
            ax_stiff.text(0.5, 0.5, "No push phases detected", ha="center", va="center", transform=ax_stiff.transAxes)

        vol_label = f"{deflated_vol:.1f} ml"

        # Configure transmission subplot
        trans_slope_txt = f"{transmission_slope:.4g} N/kPa" if transmission_slope is not None else "no slope"
        ax_trans.set_title(f"Transmission\nVol {vol_label} | dF/dP = {trans_slope_txt}")
        ax_trans.set_xlabel("Pressure (kPa)")
        ax_trans.set_ylabel("Force (N)")
        ax_trans.grid(True, alpha=0.3)
        if plotted_phases:
            ax_trans.legend(loc="best")
        
        # Configure stiffness subplot
        stiff_slope_txt = f"{stiffness_slope:.4g} N/mm" if stiffness_slope is not None else "no slope"
        ax_stiff.set_title(f"Stiffness\nVol {vol_label} | dF/dx = {stiff_slope_txt}")
        ax_stiff.set_xlabel("Displacement (mm)")
        ax_stiff.set_ylabel("Force (N)")
        ax_stiff.grid(True, alpha=0.3)
        if plotted_phases:
            ax_stiff.legend(loc="best")
        
        # Store gradients for summary plots
        if transmission_slope is not None:
            transmission_data.append((deflated_vol, transmission_slope))
        if stiffness_slope is not None:
            stiffness_data.append((deflated_vol, stiffness_slope))

    # Hide extra axes in both figures
    for j in range(n, nrows * ncols):
        r = j // ncols
        c = j % ncols
        axes_trans[r][c].axis("off")
        axes_stiff[r][c].axis("off")

    fig_trans.suptitle("Transmission (dF/dP): Force vs Pressure during push cycles", fontsize=14)
    fig_trans.tight_layout()
    
    fig_stiff.suptitle("Stiffness (dF/dx): Force vs Displacement during push cycles", fontsize=14)
    fig_stiff.tight_layout()

    output_base = Path(args.output_base).expanduser().resolve()
    output_base.parent.mkdir(parents=True, exist_ok=True)

    for fmt in args.formats:
        out = (output_base.parent / "dfdp_subplots").with_suffix(f".{fmt}")
        fig_trans.savefig(out, dpi=200, bbox_inches="tight")
        print(f"Saved: {out}")

    for fmt in args.formats:
        out = (output_base.parent / "dfdx_subplots").with_suffix(f".{fmt}")
        fig_stiff.savefig(out, dpi=200, bbox_inches="tight")
        print(f"Saved: {out}")

    print(f"Saved extracted CSV files in: {csv_dir}")
    print("Plotted target deflated volumes: 0.9, 0.8, ..., 0.0 ml")


if __name__ == "__main__":
    main()
