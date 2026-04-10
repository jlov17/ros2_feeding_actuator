# Switch Configuration Guide

## What We Learned from Old ROS1 Code

The old TMC6214 ROS1 implementation revealed important switch configuration parameters that help deal with different switch types and wiring configurations.

## Key Parameters Added

Based on the old code, these parameters are now configurable in [`tmcm6214_pump.py`](pump_control/tmcm6214_pump.py#L55-L59):

```python
# Switch configuration (from old ROS1 code)
LEFT_SWITCH_POLARITY = 0   # 0=normal, 1=inverted (for NC switches)
RIGHT_SWITCH_POLARITY = 0  # 0=normal, 1=inverted
LEFT_SWITCH_DISABLE = 0    # 0=enabled, 1=disabled
RIGHT_SWITCH_DISABLE = 0   # 0=enabled, 1=disabled
SWAP_LIMIT_SWITCHES = 0    # 0=normal, 1=swap left/right
```

## Axis Parameters (from TMCM-6214 Manual)

| AP | Parameter Name | Values | Description |
|----|----------------|--------|-------------|
| **24** | Right limit switch polarity | 0/1 | 1 inverts right switch logic |
| **25** | Left limit switch polarity | 0/1 | 1 inverts left switch logic |
| **12** | Right limit switch disable | 0/1 | 1 deactivates stop function |
| **13** | Left limit switch disable | 0/1 | 1 deactivates stop function |
| **14** | Swap limit switches | 0/1 | 1 swaps left and right switches |

## Common Use Cases

### Case 1: Normally Closed (NC) Switches

**Problem:** Your switches are NC (normally closed) instead of NO (normally open)

**Solution:** Invert the polarity
```python
LEFT_SWITCH_POLARITY = 1   # Invert
RIGHT_SWITCH_POLARITY = 1  # Invert
```

**What this does:**
- NC switch: Reads 1 when **not** pressed, 0 when pressed
- Inverting: Makes it read 0 when not pressed, 1 when pressed (like NO)

### Case 2: Only Using One Switch

**Problem:** You only have a left switch connected, right switch is floating

**Solution:** Disable the unused switch
```python
LEFT_SWITCH_DISABLE = 0   # Keep enabled
RIGHT_SWITCH_DISABLE = 1  # Disable unused switch
```

**Why:** Prevents false triggers from floating inputs

### Case 3: Switches Wired Backwards

**Problem:** Motor crashes because left/right are swapped in hardware

**Solution:** Swap them in software
```python
SWAP_LIMIT_SWITCHES = 1  # Swap left/right
```

**Alternative:** Change homing mode (Mode 1 → Mode 65)

### Case 4: Old ROS1 Configuration

The old code used this typical configuration:
```python
LEFT_SWITCH_POLARITY = 1   # Inverted (likely NC switch)
RIGHT_SWITCH_POLARITY = 0  # Normal
LEFT_SWITCH_DISABLE = 0    # Enabled for homing
RIGHT_SWITCH_DISABLE = 1   # Disabled (not used)
```

This suggests they:
- Used only the **left switch** for homing
- Had a **NC (normally closed)** left switch
- Disabled the right switch to prevent false stops

## How It Works in Code

The `configure_homing()` method now sets these before homing:

```python
def configure_homing(self):
    # Configure switch behavior
    self.send_tmcl_command('SAP', MOTOR_NUMBER, 24, RIGHT_SWITCH_POLARITY)
    self.send_tmcl_command('SAP', MOTOR_NUMBER, 25, LEFT_SWITCH_POLARITY)
    self.send_tmcl_command('SAP', MOTOR_NUMBER, 12, RIGHT_SWITCH_DISABLE)
    self.send_tmcl_command('SAP', MOTOR_NUMBER, 13, LEFT_SWITCH_DISABLE)
    self.send_tmcl_command('SAP', MOTOR_NUMBER, 14, SWAP_LIMIT_SWITCHES)
    
    # Then check switch status
    switches = self.read_switch_status(MOTOR_NUMBER)
    # ... continue with homing
```

## Troubleshooting Switch Issues

### Switch Always Reads 1 (Active)

**Likely cause:** NC switch without polarity inversion

**Test:**
1. Read switch status: `switches = self.read_switch_status(0)`
2. If home/left/right = 1 when **not** pressed → NC switch

**Fix:**
```python
LEFT_SWITCH_POLARITY = 1  # Invert for NC switch
```

### Motor Stops Immediately on Movement

**Likely cause:** Floating or misconfigured limit switch

**Fix options:**
1. Disable unused switch:
   ```python
   RIGHT_SWITCH_DISABLE = 1
   ```

2. Check wiring - ensure proper ground connection

3. Check polarity - try inverting:
   ```python
   LEFT_SWITCH_POLARITY = 1
   ```

### Homing Goes Wrong Direction

**Likely cause:** Left/right switches swapped

**Fix option 1:** Swap in software
```python
SWAP_LIMIT_SWITCHES = 1
```

**Fix option 2:** Change homing mode
```python
HOMING_MODE = 65  # Instead of Mode 1
```

### Switch Reads Correctly But Homing Fails

**Check:**
1. Verify switch is actually triggering:
   ```bash
   ros2 service call /tmcl_custom_cmd adi_tmcl/srv/TmcCustomCmd \
     "{instruction: 'GAP', instruction_type: 11, motor_num: 0, value: 0}"
   ```
   Manually press switch - output should change from 0→1

2. Verify switch is enabled:
   ```python
   LEFT_SWITCH_DISABLE = 0  # Must be 0 (enabled)
   ```

3. Check homing mode matches switch location:
   - Mode 1/7: Searches left switch
   - Mode 65/71: Searches right switch

## Testing Switch Configuration

### Step 1: Read Current Configuration
```python
# In your code or via service calls
left_pol = self.read_axis_parameter(0, 25)
right_pol = self.read_axis_parameter(0, 24)
left_dis = self.read_axis_parameter(0, 13)
right_dis = self.read_axis_parameter(0, 12)
swap = self.read_axis_parameter(0, 14)

print(f"Left polarity: {left_pol}, disabled: {left_dis}")
print(f"Right polarity: {right_pol}, disabled: {right_dis}")
print(f"Swapped: {swap}")
```

### Step 2: Test Switch Response
```python
# Before pressing switch
switches = self.read_switch_status(0)
print(f"Before: {switches}")

# Manually press the switch
input("Press the switch, then hit Enter")

# After pressing switch
switches = self.read_switch_status(0)
print(f"After: {switches}")

# Should see the corresponding switch change from 0→1
# If it goes 1→0, you need polarity inversion
```

### Step 3: Test Homing
```bash
# Launch with your configuration
ros2 launch pump_control tmcm6214.launch.py

# Watch the console for:
# - Switch status before homing
# - Movement direction
# - Stop condition
```

## Example Configurations

### Configuration A: Single NO Switch (Most Common)
```python
HOMING_MODE = 1            # Search left switch
LEFT_SWITCH_POLARITY = 0   # Normal (NO)
RIGHT_SWITCH_POLARITY = 0  # Don't care
LEFT_SWITCH_DISABLE = 0    # Enabled
RIGHT_SWITCH_DISABLE = 1   # Disabled (not used)
SWAP_LIMIT_SWITCHES = 0    # Normal
```

### Configuration B: Single NC Switch
```python
HOMING_MODE = 1            # Search left switch
LEFT_SWITCH_POLARITY = 1   # Inverted (NC)
RIGHT_SWITCH_POLARITY = 0  # Don't care
LEFT_SWITCH_DISABLE = 0    # Enabled
RIGHT_SWITCH_DISABLE = 1   # Disabled
SWAP_LIMIT_SWITCHES = 0    # Normal
```

### Configuration C: Dual Limit Switches
```python
HOMING_MODE = 3            # Search both switches
LEFT_SWITCH_POLARITY = 0   # Normal
RIGHT_SWITCH_POLARITY = 0  # Normal
LEFT_SWITCH_DISABLE = 0    # Both enabled
RIGHT_SWITCH_DISABLE = 0   # Both enabled
SWAP_LIMIT_SWITCHES = 0    # Normal
```

### Configuration D: Hardware Wired Backwards
```python
HOMING_MODE = 1            # Still say "left"
LEFT_SWITCH_POLARITY = 0   
RIGHT_SWITCH_POLARITY = 0  
LEFT_SWITCH_DISABLE = 0    
RIGHT_SWITCH_DISABLE = 1   
SWAP_LIMIT_SWITCHES = 1    # But swap them!
```

## Reference: Old ROS1 Code Analysis

The old implementation showed this pattern:
```python
motor.axis.right_limit_polarity = 0
motor.axis.left_limit_polarity = 1        # NC switch
motor.axis.left_limit_switch_disabled = 0
motor.axis.right_limit_switch_disabled = 1  # Not used
motor.axis.swap_limit_switches = 0

# Then homing
motor.reference_search(0)  # Mode 0/1: left switch
```

This tells us their hardware had:
- ✅ Left limit switch (NC type)
- ❌ No right limit switch
- 🏠 Homing to left position

## Further Reading

- [TMCL_COMMANDS.md](TMCL_COMMANDS.md) - Complete axis parameter reference
- [HOMING_SETUP.md](HOMING_SETUP.md) - Homing configuration guide
- TMCM-6214 Firmware Manual - Section on limit switches
