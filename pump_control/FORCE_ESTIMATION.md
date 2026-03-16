# Force Estimation System

Complete workflow for model-based force estimation using pressure sensors.

## Overview

The force estimation system consists of three nodes:

1. **P-V Model Node** (`pv_model.py`) - Characterizes bellow pressure-volume relationship
2. **Force Estimator Node** (`force_estimator.py`) - Real-time force estimation
3. **Characterization** (from `characterisation.py` + `characterisation_plots.py`) - Offline transmission calibration

## Workflow

### Step 1: Transmission Calibration (Offline)

This determines how force affects pressure at different volumes: dF/dP(V)

```bash
# Run characterization sequence
python3 characterisation.py

# Analyze and get transmission polynomial
python3 characterisation_plots.py

# Copy the transmission coefficients from terminal output:
# "Transmission polynomial coefficients (degree 3):"
# "Coefficients array: [a b c d]"

# Edit force_estimator.py and paste coefficients at the top:
# TRANSMISSION_COEFFS = np.array([a, b, c, d])
```

### Step 2: P-V Model (Online/Startup)

This characterizes the bellow's internal pressure-volume relationship.

```bash
# Run P-V characterization
python3 pv_model.py

# The node will:
# - Cycle bellow from 1ml -> 0ml -> 1ml (3 times)
# - Fit polynomial P(V)
# - Save coefficients to characterisation_data/pv_model_coeffs.txt
# - Save plot to characterisation_data/
```

### Step 3: Force Estimation (Runtime)

Real-time force estimation using both models.

```bash
# Start force estimator
python3 force_estimator.py

# The node will:
# - Load P-V coefficients from characterisation_data/pv_model_coeffs.txt
# - Subscribe to /pressure and /motor_pos
# - Publish estimated force on /force_estimated
```

## Theory

### Force Estimation Formula

```
P_total = measured pressure (bellows + gripper pressure)
P_internal(V) = predicted bellow pressure from P-V model
ΔP = P_total - P_internal = pressure from external force
F_estimated = ΔP × transmission(V)
```

Where:
- `P_internal(V) = a₀V³ + a₁V² + a₂V + a₃` (from P-V model)
- `transmission(V) = b₀V³ + b₁V² + b₂V + b³` (from characterization, units: N/kPa)

### ROS Topics

**Published:**
- `/force_estimated` (Float32) - Estimated force in Newtons

**Subscribed:**
- `/pressure` (Float32) - Total pressure sensor reading in kPa
- `/motor_pos` (Int32MultiArray) - Motor positions in steps

**Files:**
- `characterisation_data/pv_model_coeffs.txt` - P-V polynomial coefficients (shared between nodes)

## Files

- `pv_model.py` - P-V characterization node
- `force_estimator.py` - Force estimation node (edit TRANSMISSION_COEFFS at top)
- `characterisation.py` - Transmission calibration data collection
- `characterisation_plots.py` - Data analysis and polynomial fitting

## Configuration

### Transmission Coefficients

After running characterization, edit `force_estimator.py` at the top:

```python
# ============================================================================
# CONFIGURATION: Transmission Coefficients from Characterization
# ============================================================================
TRANSMISSION_COEFFS = np.array([a, b, c, d])  # Paste your values here
# ============================================================================
```

The coefficients are printed by `characterisation_plots.py` in the format:
```
Transmission polynomial coefficients (degree 3):
  dF/dP(V) = a*V³ + b*V² + c*V + d
  Coefficients array: [a b c d]
```

### P-V Model Settings

Edit `pv_model.py`:
```python
MIN_VOLUME_ML = 0.0
MAX_VOLUME_ML = 1.0
VOLUME_STEP_ML = 0.05  # Volume increment
NUM_CYCLES = 3  # Number of cycles
POLY_DEGREE = 3  # Polynomial degree
```

## Quick Start (Full Pipeline)

```bash
# 1. Offline calibration (once)
python3 characterisation.py
python3 characterisation_plots.py
# Edit force_estimator.py and paste transmission coefficients at top

# 2. P-V modeling (at startup or when bellow changes)
python3 pv_model.py

# 3. Force estimation (runtime)
python3 force_estimator.py
```

## Notes

- **Transmission calibration** should be done once for a given actuator setup
- **P-V modeling** should be redone if bellow properties change or at system startup
- Both models assume ambient temperature/pressure conditions remain relatively stable
- The system requires accurate pressure sensor calibration
