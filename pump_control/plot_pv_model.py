#!/usr/bin/env python3
"""
Plot the saved P-V model polynomial.
Loads coefficients from characterisation_data/pv_model_coeffs.txt and displays the curve.
"""
import numpy as np
import matplotlib.pyplot as plt
from pathlib import Path
import os


def get_pkg_src_root():
    """Find the pump_control package source root."""
    # Try to find it from this file's location
    script_dir = Path(__file__).resolve().parent
    
    # Go up one level to package root
    pkg_root = script_dir.parent
    
    # Verify it's the right directory
    if (pkg_root / 'package.xml').exists() and (pkg_root / 'pump_control').is_dir():
        return pkg_root
    
    # Fallback: hardcoded path
    fallback = Path.home() / 'ros2_ws' / 'src' / 'pump_control'
    if fallback.exists():
        return fallback
    
    # Last resort: use relative to script
    return script_dir.parent


def plot_pv_model():
    """Load raw P-V data and fit polynomial."""
    pkg_root = get_pkg_src_root()
    
    # Load raw data
    raw_data_file = pkg_root / "characterisation_data" / "pv_model_raw_data.csv"
    
    if not raw_data_file.exists():
        print(f"❌ Raw P-V data file not found: {raw_data_file}")
        print("Run 'ros2 run pump_control pv_model' first to generate data!")
        return
    
    try:
        raw_data = np.loadtxt(raw_data_file, delimiter=',', skiprows=1)
        raw_volumes = raw_data[:, 0]
        raw_pressures = raw_data[:, 1]
        print(f"✓ Loaded {len(raw_volumes)} raw data points from {raw_data_file}")
    except Exception as e:
        print(f"❌ Failed to load raw data: {e}")
        return
    
    # Fit polynomial to the raw data (degree 3)
    poly_degree = 3
    print(f"\nFitting polynomial of degree {poly_degree}...")
    
    try:
        coeffs = np.polyfit(raw_volumes, raw_pressures, poly_degree)
        pv_poly = np.poly1d(coeffs)
        print(f"✓ Polynomial fit complete")
        print(f"  Coefficients: {coeffs}")
        
        # Create polynomial equation string
        equation = "P(V) = "
        for i, coeff in enumerate(coeffs):
            power = poly_degree - i
            if i > 0:
                equation += " + " if coeff >= 0 else " - "
                equation += f"{abs(coeff):.4f}"
            else:
                equation += f"{coeff:.4f}"
            
            if power > 0:
                equation += f"*V^{power}" if power > 1 else "*V"
        
        print(f"  {equation}")
        
        # Calculate R² (coefficient of determination)
        pressures_pred = pv_poly(raw_volumes)
        ss_res = np.sum((raw_pressures - pressures_pred) ** 2)
        ss_tot = np.sum((raw_pressures - np.mean(raw_pressures)) ** 2)
        r_squared = 1 - (ss_res / ss_tot)
        print(f"  R² = {r_squared:.4f}")
        
    except Exception as e:
        print(f"❌ Failed to fit polynomial: {e}")
        return
    
    # Generate smooth fitted curve for plotting
    volumes = np.linspace(min(raw_volumes), max(raw_volumes), 200)
    pressures = pv_poly(volumes)
    
    # Create plot
    fig, ax = plt.subplots(figsize=(10, 6))
    
    # Plot raw data points
    ax.plot(raw_volumes, raw_pressures, 'o', color='lightgray', 
            markersize=2, alpha=0.5, label=f'Raw data ({len(raw_volumes)} points)')
    
    # Plot fitted polynomial
    ax.plot(volumes, pressures, 'b-', linewidth=2.5, label=f'Polynomial fit (degree {poly_degree})')
    
    # Mark key points
    ax.scatter([0, 0.5, 1.0], [pv_poly(0), pv_poly(0.5), pv_poly(1.0)], 
               color='red', s=100, zorder=5, label='Key points')
    
    ax.set_xlabel('Volume (ml)', fontsize=12)
    ax.set_ylabel('Internal Pressure (kPa)', fontsize=12)
    ax.set_title(f'Bellow P-V Model (R² = {r_squared:.4f})', fontsize=14, fontweight='bold')
    ax.grid(True, alpha=0.3)
    ax.legend()
    
    # Add text annotations for key points
    for v in [0, 0.5, 1.0]:
        p = pv_poly(v)
        ax.annotate(f'{v:.1f}ml\n{p:.2f}kPa', 
                   xy=(v, p), xytext=(10, 10),
                   textcoords='offset points', fontsize=9,
                   bbox=dict(boxstyle='round,pad=0.3', facecolor='yellow', alpha=0.5),
                   arrowprops=dict(arrowstyle='->', connectionstyle='arc3,rad=0'))
    
    plt.tight_layout()
    
    # Save plot
    output_file = pkg_root / "characterisation_data" / "pv_model_fit.png"
    plt.savefig(output_file, dpi=150, bbox_inches='tight')
    print(f"\n✓ Plot saved to {output_file}")
    
    print(f"\nKey values:")
    print(f"  P(0.0ml) = {pv_poly(0.0):.3f} kPa")
    print(f"  P(0.5ml) = {pv_poly(0.5):.3f} kPa")
    print(f"  P(1.0ml) = {pv_poly(1.0):.3f} kPa")
    print(f"  Range: {pv_poly(1.0) - pv_poly(0.0):.3f} kPa")
    
    plt.show()


def main():
    print("\n" + "="*60)
    print("P-V Model Visualization")
    print("="*60 + "\n")
    plot_pv_model()


if __name__ == '__main__':
    main()
