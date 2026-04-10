#!/usr/bin/env python3
"""
P-V Model Node: Characterizes bellow pressure-volume relationship.

Deflates bellow from 1ml to 0ml and back to 1ml, repeating 3 times.
Plots P-V curve and fits polynomial for use in force estimation.
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Int32MultiArray, Float32MultiArray
import time
import numpy as np
import matplotlib.pyplot as plt
from pathlib import Path
from datetime import datetime

# Support both ROS2 package import and direct script execution
try:
    from pump_control.motor_utils import ml_to_steps, steps_to_ml, mm_to_steps, get_pkg_src_root
    from pump_control.motor_config import SLOW_SPEED
except ModuleNotFoundError:
    from motor_utils import ml_to_steps, steps_to_ml, mm_to_steps, get_pkg_src_root
    from motor_config import SLOW_SPEED


class PVModel(Node):
    """Node for characterizing bellow pressure-volume relationship."""
    
    # Configuration
    BELL_MOTOR_ID = 0
    GRIPPER_MOTOR_ID = 1
    MIN_VOLUME_ML = 0.3
    MAX_VOLUME_ML = 1.0
    NUM_CYCLES = 1  # Number of deflation/inflation cycles
    POLY_DEGREE = 3  # Polynomial degree for P(V) fit
    OUTLIER_THRESHOLD = 2.5  # Z-score threshold for outlier removal (0 to disable)
    MEDIAN_FILTER_WINDOW = 15  # Rolling median window for pressure stream (0 to disable)
    IDLE_BELL_ML = 0.5   # Bellow volume at idle position
    IDLE_GRIPPER_ML = 0.5  # Gripper volume at idle position
    IDLE_X_MM = 5.0     # Translation forward distance at idle position (mm)
    GRIPPER_INFLATE_ML = 0.1  # Gripper inflation amount during characterization
    
    def __init__(self):
        super().__init__('pv_model')
        
        # Publisher for motor commands (all 3 motors: bell, gripper, x)
        self.motor_pub = self.create_publisher(Int32MultiArray, '/motor_cmd', 10)
        
        # Publisher for motor speed parameters
        self.speed_pub = self.create_publisher(Float32MultiArray, '/motor_speed_params', 10)
        
        # Subscribe to pressure sensor
        self.pressure_sub = self.create_subscription(
            Float32, '/pressure', self.pressure_callback, 10)
        
        # Subscribe to motor positions
        self.motor_pos_sub = self.create_subscription(
            Int32MultiArray, '/motor_pos', self.motor_pos_callback, 10)
        
        self.current_pressure = 0.0
        self.current_positions = [0, 0, 0]  # [bell, gripper, x]
        self.pv_data = []  # List of (volume, pressure) tuples
        self.idle_x_steps = mm_to_steps(self.IDLE_X_MM)  # Fixed for whole experiment
        self._robot_connected = False  # Set True once first /motor_pos received
        
        self.get_logger().info("P-V Model node started.")
        self.get_logger().warn("Waiting for robot connection (/motor_pos)...")
    
    def pressure_callback(self, msg):
        """Callback for pressure sensor readings."""
        self.current_pressure = msg.data
    
    def motor_pos_callback(self, msg):
        """Callback for motor positions."""
        self.current_positions = list(msg.data)
        if not self._robot_connected:
            self._robot_connected = True
            self.get_logger().info("Robot connected (/motor_pos received).")
    
    def wait_for_position(self, target_bell: int, target_x: int, tolerance: int = 5):
        """Block until bellow and translation reach target positions."""
        timeout = 90.0  # seconds — full bellow travel at slow speed takes ~51s
        start = time.time()
        warned = False
        while True:
            rclpy.spin_once(self, timeout_sec=0.01)
            if not self._robot_connected:
                if not warned and (time.time() - start) > 5.0:
                    self.get_logger().warn("No /motor_pos received - is the robot connected?")
                    warned = True
                time.sleep(0.01)
                continue
            bell_ok = abs(self.current_positions[0] - target_bell) <= tolerance
            x_ok = abs(self.current_positions[2] - target_x) <= tolerance
            if bell_ok and x_ok:
                break
            if (time.time() - start) > timeout:
                self.get_logger().error(
                    f"Timeout waiting for position! "
                    f"bell={self.current_positions[0]} (target={target_bell}), "
                    f"x={self.current_positions[2]} (target={target_x})")
                break
            time.sleep(0.01)
    
    def wait_for_gripper(self, target_gripper: int, tolerance: int = 5):
        """Block until gripper reaches target position."""
        timeout = 90.0
        start = time.time()
        while True:
            rclpy.spin_once(self, timeout_sec=0.01)
            if not self._robot_connected:
                time.sleep(0.01)
                continue
            gripper_ok = abs(self.current_positions[1] - target_gripper) <= tolerance
            if gripper_ok:
                break
            if (time.time() - start) > timeout:
                self.get_logger().error(
                    f"Timeout waiting for gripper! "
                    f"gripper={self.current_positions[1]} (target={target_gripper})")
                break
            time.sleep(0.01)
    
    def set_motor_speed(self, motor_id, vmax, amax, dmax, vstart=0, vstop=10):
        """Set speed parameters for a specific motor."""
        msg = Float32MultiArray()
        msg.data = [float(motor_id), float(vmax), float(amax), float(dmax), float(vstart), float(vstop)]
        self.speed_pub.publish(msg)
        self.get_logger().info(f'Motor {motor_id}: VMAX={vmax}, AMAX={amax}, DMAX={dmax}')
        time.sleep(0.15)

    def send_cmd(self, bell_steps: int, x_steps: int, gripper_steps: int = 0):
        """Publish motor command with gripper control."""
        msg = Int32MultiArray()
        msg.data = [int(bell_steps), int(gripper_steps), int(x_steps)]
        self.motor_pub.publish(msg)

    def move_to_idle(self):
        """Move bellow to idle volume and translation to idle position."""
        self.get_logger().info(
            f"Moving to idle: bellow={self.IDLE_BELL_ML}ml, gripper={self.IDLE_GRIPPER_ML}ml, x={self.IDLE_X_MM}mm")
        bell_steps = ml_to_steps(self.IDLE_BELL_ML)
        gripper_steps = ml_to_steps(self.IDLE_GRIPPER_ML)
        self.send_cmd(bell_steps, self.idle_x_steps, gripper_steps)
        self.wait_for_position(bell_steps, self.idle_x_steps)
        self.wait_for_gripper(gripper_steps)

    def record_during_motion(self, target_volume_ml: float, gripper_ml: float = 0.0):
        """Command a single smooth move and record (volume, pressure) continuously until reached."""
        target_steps = ml_to_steps(target_volume_ml)
        gripper_steps = ml_to_steps(gripper_ml)
        self.get_logger().info(
            f"Moving to {target_volume_ml:.2f}ml (target={target_steps} steps), "
            f"currently at {steps_to_ml(self.current_positions[0]):.2f}ml ({self.current_positions[0]} steps)")
        self.send_cmd(target_steps, self.idle_x_steps, gripper_steps)
        
        timeout = 90.0  # seconds — full bellow travel at slow speed takes ~51s
        start = time.time()
        while True:
            rclpy.spin_once(self, timeout_sec=0.005)
            bell_steps = self.current_positions[0]
            volume = steps_to_ml(bell_steps)
            self.pv_data.append((volume, self.current_pressure))
            
            if abs(bell_steps - target_steps) <= 5:
                self.get_logger().info(
                    f"Reached {volume:.3f}ml ({bell_steps} steps) — target was {target_volume_ml:.2f}ml")
                break
            if (time.time() - start) > timeout:
                self.get_logger().error("Timeout during motion recording!")
                break
            time.sleep(0.005)

    def set_volume(self, volume_ml: float, gripper_ml: float = 0.0):
        """Command bellow to specific volume, translation stays at idle."""
        bell_steps = ml_to_steps(volume_ml)
        gripper_steps = ml_to_steps(gripper_ml)
        self.send_cmd(bell_steps, self.idle_x_steps, gripper_steps)
    
    def run_pv_characterization(self):
        self.get_logger().info("Starting P-V Characterization")
        self.get_logger().info(f"Cycles: {self.NUM_CYCLES}, Range: {self.MIN_VOLUME_ML}-{self.MAX_VOLUME_ML}ml")
        
        # Step 1: Move to idle position
        self.move_to_idle()
        input("\nIdle position reached. Press Enter to start P-V characterization...")
        
        # Step 2: Set slow speed on all motors (same as characterisation)
        self.get_logger().info("Setting slow speed for all motors...")
        for motor_id in range(3):
            self.set_motor_speed(motor_id=motor_id, **SLOW_SPEED)
        
        # Step 3: Inflate bellow to max volume and wait
        self.get_logger().info(f"Inflating bellow to max ({self.MAX_VOLUME_ML}ml)...")
        max_steps = ml_to_steps(self.MAX_VOLUME_ML)
        idle_gripper_steps = ml_to_steps(self.IDLE_GRIPPER_ML)
        self.set_volume(self.MAX_VOLUME_ML, gripper_ml=self.IDLE_GRIPPER_ML)
        self.wait_for_position(max_steps, self.idle_x_steps)
        self.get_logger().info(f"✓ Bellow at {self.MAX_VOLUME_ML}ml")
        
        # Step 4: Inflate gripper to grip the bellow (add 0.1ml to idle 0.5ml = 0.6ml)
        gripper_gripped_ml = self.IDLE_GRIPPER_ML + self.GRIPPER_INFLATE_ML
        self.get_logger().info(f"\nInflating back gripper from {self.IDLE_GRIPPER_ML}ml to {gripper_gripped_ml}ml...")
        gripper_gripped_steps = ml_to_steps(gripper_gripped_ml)
        self.set_volume(self.MAX_VOLUME_ML, gripper_ml=gripper_gripped_ml)
        self.wait_for_gripper(gripper_gripped_steps)
        time.sleep(0.5)  # Wait for gripper to stabilize
        self.get_logger().info("✓ Gripper inflated, bellow is now gripped")
        
        # Run cycles with gripper gripped
        for cycle in range(1, self.NUM_CYCLES + 1):
            self.get_logger().info(f"\n--- Cycle {cycle}/{self.NUM_CYCLES} (gripped) ---")
            
            # Deflation: smooth move 1ml -> 0ml, record continuously (gripper stays inflated)
            self.get_logger().info("Deflating (while gripped)")
            self.record_during_motion(self.MIN_VOLUME_ML, gripper_ml=gripper_gripped_ml)
            
            # Inflation: smooth move 0ml -> 1ml, record continuously (gripper stays inflated)
            self.get_logger().info("Inflating (while gripped)")
            self.record_during_motion(self.MAX_VOLUME_ML, gripper_ml=gripper_gripped_ml)
        
        # Step 5: Release gripper after returning to full inflation (back to idle 0.5ml)
        self.get_logger().info("\n✓ Back at full inflation, releasing gripper...")
        self.set_volume(self.MAX_VOLUME_ML, gripper_ml=self.IDLE_GRIPPER_ML)
        self.wait_for_gripper(idle_gripper_steps)
        self.get_logger().info("✓ Gripper released (back to idle)")
        
        self.get_logger().info(f"\n✓ Collected {len(self.pv_data)} P-V data points")
    
    def filter_pressure_stream(self):
        """Apply rolling median to the pressure stream in pv_data to remove spikes."""
        window = self.MEDIAN_FILTER_WINDOW
        if window <= 0 or len(self.pv_data) < window:
            return
        volumes = [v for v, p in self.pv_data]
        pressures = np.array([p for v, p in self.pv_data])
        half = window // 2
        filtered = pressures.copy()
        for i in range(len(pressures)):
            lo = max(0, i - half)
            hi = min(len(pressures), i + half + 1)
            filtered[i] = np.median(pressures[lo:hi])
        self.pv_data = list(zip(volumes, filtered.tolist()))
        self.get_logger().info(f"Applied rolling median filter (window={window}) to pressure stream.")

    def remove_outliers(self, volumes: np.ndarray, pressures: np.ndarray) -> tuple:
        """Remove outliers using z-score on pressure values then residual-based filtering."""
        threshold = self.OUTLIER_THRESHOLD
        if threshold <= 0 or len(pressures) < 3:
            return volumes, pressures

        # Step 1: z-score on pressure
        p_std = np.std(pressures)
        if p_std > 0:
            mask = np.abs((pressures - np.mean(pressures)) / p_std) < threshold
            volumes, pressures = volumes[mask], pressures[mask]

        # Step 2: residual-based filtering using a preliminary polynomial fit
        if len(volumes) >= self.POLY_DEGREE + 1:
            coeffs_tmp = np.polyfit(volumes, pressures, self.POLY_DEGREE)
            residuals = pressures - np.poly1d(coeffs_tmp)(volumes)
            res_std = np.std(residuals)
            if res_std > 0:
                mask = np.abs(residuals / res_std) < threshold
                volumes, pressures = volumes[mask], pressures[mask]

        return volumes, pressures

    def fit_and_plot_pv_curve(self):
        """Fit polynomial to P-V data and create plots."""
        if len(self.pv_data) < 4:
            self.get_logger().error("Not enough data for fitting!")
            return None
        
        # Extract volumes and pressures
        volumes = np.array([v for v, p in self.pv_data])
        pressures = np.array([p for v, p in self.pv_data])
        
        # Remove outliers before fitting
        volumes_clean, pressures_clean = self.remove_outliers(volumes.copy(), pressures.copy())
        n_removed = len(volumes) - len(volumes_clean)
        if n_removed > 0:
            self.get_logger().info(f"Removed {n_removed} outlier points (threshold={self.OUTLIER_THRESHOLD})")
        
        # Fit polynomial P(V) on cleaned data
        pv_coeffs = np.polyfit(volumes_clean, pressures_clean, self.POLY_DEGREE)
        pv_poly = np.poly1d(pv_coeffs)
        
        self.get_logger().info("\n" + "="*60)
        self.get_logger().info("P-V Model Polynomial Fit")
        self.get_logger().info("="*60)
        
        # Print polynomial equation
        equation = "P(V) = "
        for i, coeff in enumerate(pv_coeffs):
            power = self.POLY_DEGREE - i
            if i > 0:
                equation += " + " if coeff >= 0 else " - "
                equation += f"{abs(coeff):.6f}"
            else:
                equation += f"{coeff:.6f}"
            
            if power > 0:
                equation += f"*V^{power}" if power > 1 else "*V"
        
        self.get_logger().info(equation)
        self.get_logger().info(f"Coefficients: {pv_coeffs}")
        
        # Create plot
        fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14, 6))
        
        # Plot 1: All data points with fit
        volumes_smooth = np.linspace(min(volumes_clean), max(volumes_clean), 100)
        pressures_fit = pv_poly(volumes_smooth)
        
        ax1.plot(volumes, pressures, 'o', color='lightgray', markersize=3, alpha=0.4, label='Raw data')
        ax1.plot(volumes_clean, pressures_clean, 'o', color='tab:blue', markersize=3, alpha=0.6, label='Clean data')
        ax1.plot(volumes_smooth, pressures_fit, '-', color='tab:red', linewidth=2, label=f'Polynomial fit (n={self.POLY_DEGREE})')
        ax1.set_xlabel('Volume (ml)', fontsize=12)
        ax1.set_ylabel('Pressure (kPa)', fontsize=12)
        ax1.set_title('P-V Relationship', fontsize=14)
        ax1.set_xlim(self.MIN_VOLUME_ML, self.MAX_VOLUME_ML)
        ax1.grid(True, alpha=0.3)
        ax1.legend()
        
        # Plot 2: Residuals on clean data
        pressures_pred = pv_poly(volumes_clean)
        residuals = pressures_clean - pressures_pred
        
        ax2.plot(volumes_clean, residuals, 'o', color='tab:orange', markersize=3, alpha=0.5)
        ax2.axhline(y=0, color='black', linestyle='--', linewidth=1)
        ax2.set_xlabel('Volume (ml)', fontsize=12)
        ax2.set_ylabel('Residual (kPa)', fontsize=12)
        ax2.set_title('Fit Residuals', fontsize=14)
        ax2.set_xlim(self.MIN_VOLUME_ML, self.MAX_VOLUME_ML)
        ax2.grid(True, alpha=0.3)
        
        fig.suptitle(f'Bellow P-V Characterization ({self.NUM_CYCLES} cycles)', fontsize=16)
        fig.tight_layout()
        
        # Save plot to package source root
        pkg_root = get_pkg_src_root()
        for fmt in ['png', 'svg']:
            output_file = pkg_root / f"pv_model.{fmt}"
            fig.savefig(output_file, dpi=200, bbox_inches='tight')
            self.get_logger().info(f"Saved plot: {output_file}")
        
        # Don't show plot here - will be shown in main() after saving coefficients
        # plt.show() is called in main() AFTER save_coefficients()
        
        return pv_coeffs
    
    def save_coefficients(self, coeffs: np.ndarray):
        """Save P-V model coefficients to file for force estimator."""
        output_dir = get_pkg_src_root() / "characterisation_data"
        output_dir.mkdir(parents=True, exist_ok=True)
        coeff_file = output_dir / "pv_model_coeffs.txt"
        
        # Save coefficients
        np.savetxt(coeff_file, coeffs, header='P-V polynomial coefficients: P(V) = a*V^3 + b*V^2 + c*V + d')
        
        self.get_logger().info(f"\n✓ Saved P-V coefficients to {coeff_file}")
        self.get_logger().info(f"Coefficients: {coeffs}")
    
    def save_raw_data(self):
        """Save raw P-V data points to CSV for later visualization."""
        output_dir = get_pkg_src_root() / "characterisation_data"
        output_dir.mkdir(parents=True, exist_ok=True)
        data_file = output_dir / "pv_model_raw_data.csv"
        
        # Save as CSV with header
        data_array = np.array(self.pv_data)
        np.savetxt(data_file, data_array, delimiter=',', 
                   header='Volume (ml), Pressure (kPa)', comments='')
        
        self.get_logger().info(f"✓ Saved {len(self.pv_data)} raw P-V data points to {data_file}")


def main():
    rclpy.init()
    node = PVModel()
    
    try:
        # Run characterization
        node.run_pv_characterization()
        
        # Filter pressure stream before plotting
        node.filter_pressure_stream()
        
        # Save raw data before fitting
        node.save_raw_data()
        
        # Fit and plot
        coeffs = node.fit_and_plot_pv_curve()
        
        # Save coefficients immediately (before plot window might be closed)
        if coeffs is not None:
            node.save_coefficients(coeffs)
            
            node.get_logger().info("\n" + "#"*60)
            node.get_logger().info("P-V CHARACTERIZATION COMPLETE")
            node.get_logger().info("#"*60)
            node.get_logger().info("Close the plot window to exit...")
            
            # Keep plot window open
            plt.show()
            
    except KeyboardInterrupt:
        node.get_logger().info("\nInterrupted by user.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
