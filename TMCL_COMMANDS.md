# TMCL Commands Reference

## Service Definition

```
adi_tmcl/srv/TmcCustomCmd

Request:
  string instruction       # Command: 'SAP', 'GAP', 'SGP', 'GGP', 'RFS', 'MVP'
  uint16 instruction_type  # Parameter number
  uint8 motor_num          # Motor/axis number (0-5)
  int32 value              # Value to set (or 0 for read commands)

Response:
  int32 output             # Returned value
  bool result              # Success/failure
```

## Command Types

### SAP - Set Axis Parameter
**Write** a motor-specific parameter (e.g., speed, acceleration, mode)

```python
# Example: Set max velocity (AP 4) to 2000
self.send_tmcl_command('SAP', motor_num=0, param_num=4, value=2000)
```

### GAP - Get Axis Parameter  
**Read** a motor-specific parameter or status

```python
# Example: Read actual velocity (AP 3)
response = self.send_tmcl_command('GAP', motor_num=0, param_num=3, value=0)
velocity = response.output  # Read from output field
```

### SGP - Set Global Parameter
**Write** a board-wide parameter (affects all motors)

```python
# Example: Set CAN bit rate (GP 69)
self.send_tmcl_command('SGP', motor_num=0, param_num=69, value=1000)
```

### GGP - Get Global Parameter
**Read** a board-wide parameter

```python
# Example: Read board voltage (GP 5)
response = self.send_tmcl_command('GGP', motor_num=0, param_num=5, value=0)
voltage = response.output
```

## Common Axis Parameters (AP)

### Motion Parameters
| AP  | Name | Read/Write | Description |
|-----|------|------------|-------------|
| 0   | Target position | W | Absolute position to move to |
| 1   | Actual position | R | Current position |
| 2   | Target velocity | W | Target velocity (rpm or microsteps/sec) |
| 3   | Actual velocity | R | Current velocity |
| 4   | Maximum velocity | RW | Max allowed velocity |
| 5   | Maximum acceleration | RW | Max acceleration |
| 6   | Maximum current | RW | Max motor current (mA) |
| 7   | Standby current | RW | Holding current when stationary |
| 135 | Actual current | R | Current motor current |

### Switch Status (Input Sensors)
| AP  | Name | Type | Description |
|-----|------|------|-------------|
| **9** | **Home switch** | R | Home switch state (0=open, 1=active) |
| **10** | **Right limit switch** | R | Right limit switch state (0=open, 1=active) |
| **11** | **Left limit switch** | R | Left limit switch state (0=open, 1=active) |
| **12**  | **Right limit disable** | RW | Deactivates right limit stop function if set to 1 |
| **13**  | **Left limit disable** | RW | Deactivates left limit stop function if set to 1 |
| 14  | Swap limit switches | RW | Swaps left and right switches if set to 1 |
| **24**  | **Right switch polarity** | RW | Inverts right limit switch logic if set to 1 |
| **25**  | **Left switch polarity** | RW | Inverts left limit switch logic if set to 1 |
| 26  | Soft stop enable | RW | Use soft stop when limit switch hit |

**Note:** Parameters 12, 13, 14, 24, 25 are useful for configuring switch behavior. See [SWITCH_CONFIGURATION.md](SWITCH_CONFIGURATION.md) for detailed examples.

### Homing Parameters
| AP  | Name | RW | Description |
|-----|------|-----|-------------|
| **193** | **Homing mode** | W | Reference search mode (see below) |
| **194** | **Homing velocity** | W | Search velocity |
| **195** | **Homing switch speed** | W | Speed when approaching switch |
| 196 | Homing acceleration | W | Acceleration during homing |

### Motor Status
| AP  | Name | Type | Description |
|-----|------|------|-------------|
| 156 | Actual load value | R | Motor load (0-1000, 1000=full load) |
| 206 | Actual encoder position | R | Encoder position (if encoder attached) |
| 209 | Encoder deviation | R | Position error between target and encoder |

## Homing Modes (AP 193)

| Mode | Description | Use Case |
|------|-------------|----------|
| **1** | Search for left end switch | Most common for single switch |
| **65** | Search for right end switch (1+64) | Opposite direction |
| 3 | Search for left, then right | Center between two switches |
| 5 | Search for negative hard stop | No switch needed |
| **7** | Search for left switch + encoder index | Most precise (if encoder available) |
| **71** | Search for right switch + encoder index (7+64) | Precise, opposite direction |
| 8 | Search for home switch | If separate home switch |

**Direction reversal:** Add 64 to any mode to search right instead of left
- Example: Mode 1 (left) + 64 = Mode 65 (right)
- Example: Mode 7 (left+index) + 64 = Mode 71 (right+index)

**Tip:** Start with mode 1 or 65, upgrade to 7 or 71 if you have an encoder.

## Switch Access Examples

### Example 1: Check if Switch is Pressed

```python
# Read home switch status
home_switch = self.read_axis_parameter(motor_num=0, param_num=9)

if home_switch == 1:
    print("Home switch is ACTIVE (pressed)")
else:
    print("Home switch is OPEN (not pressed)")

# Read left limit switch
left_switch = self.read_axis_parameter(motor_num=0, param_num=11)
```

### Example 2: Monitor Switches During Motion

```python
def monitor_switches(self):
    """Continuously monitor switch states"""
    switches = self.read_switch_status(motor_num=0)
    
    self.get_logger().info(
        f"Switches - Home: {switches['home']}, "
        f"Left: {switches['left']}, "
        f"Right: {switches['right']}"
    )
    
    # Check if any switch is active
    if switches['home'] == 1:
        self.get_logger().warn("Home switch activated!")
    if switches['left'] == 1:
        self.get_logger().warn("Left limit switch activated!")
    if switches['right'] == 1:
        self.get_logger().warn("Right limit switch activated!")
```

### Example 3: Safe Move with Switch Protection

```python
def safe_move_left(self, steps):
    """Move left, but stop if limit switch is hit"""
    
    # Check left limit switch before moving
    left_switch = self.read_axis_parameter(0, 11)  # AP 11: Left limit
    if left_switch == 1:
        self.get_logger().error("Cannot move left - limit switch already active!")
        return False
    
    # Start move
    self.send_relpos_command(-steps)
    
    # Monitor during move
    while abs(self.motor_velocity) > 10:
        rclpy.spin_once(self, timeout_sec=0.1)
        
        # Check limit switch
        if self.read_axis_parameter(0, 11) == 1:
            self.get_logger().warn("Left limit switch hit - stopping!")
            self.send_abspos_command(self.motor_position)  # Stop
            return False
    
    return True
```

### Example 4: Read All Motor Status

```python
def read_full_motor_status(self):
    """Read comprehensive motor status"""
    motor = 0
    
    status = {
        'position': self.read_axis_parameter(motor, 1),
        'velocity': self.read_axis_parameter(motor, 3),
        'current': self.read_axis_parameter(motor, 135),
        'load': self.read_axis_parameter(motor, 156),
        'home_switch': self.read_axis_parameter(motor, 9),
        'left_switch': self.read_axis_parameter(motor, 11),
        'right_switch': self.read_axis_parameter(motor, 10),
    }
    
    return status
```

## Common Parameter Workflows

### Workflow 1: Configure Motor Speeds

```python
# Set motion parameters for smooth operation
motor = 0
self.send_tmcl_command('SAP', motor, 4, 2000)   # Max velocity
self.send_tmcl_command('SAP', motor, 5, 1000)   # Max acceleration
self.send_tmcl_command('SAP', motor, 11, 500)   # Max deceleration
```

### Workflow 2: Configure Current Limits

```python
# Set current parameters
motor = 0
self.send_tmcl_command('SAP', motor, 6, 1500)   # Max current (1500 mA)
self.send_tmcl_command('SAP', motor, 7, 500)    # Standby current (500 mA)
```

### Workflow 3: Complete Homing Setup

```python
def setup_homing(self, motor_num):
    """Configure all homing parameters"""
    
    # Read current switch state
    print("Initial switch states:")
    switches = self.read_switch_status(motor_num)
    print(f"  Home: {switches['home']}, Left: {switches['left']}, Right: {switches['right']}")
    
    # Configure homing
    self.send_tmcl_command('SAP', motor_num, 193, 1)     # Mode: left switch
    # Or for right switch: mode 65 (1+64)
    # self.send_tmcl_command('SAP', motor_num, 193, 65)
    self.send_tmcl_command('SAP', motor_num, 194, 2000)  # Search velocity
    self.send_tmcl_command('SAP', motor_num, 195, 200)   # Switch speed
    self.send_tmcl_command('SAP', motor_num, 196, 500)   # Acceleration
    
    # Start homing
    self.send_tmcl_command('RFS', motor_num, 0, 0)
    print("Homing started...")
```

## Using from Command Line

You can also test TMCL commands directly:

```bash
# Call service manually to read home switch (AP 9)
ros2 service call /tmcl_custom_cmd adi_tmcl/srv/TmcCustomCmd \
  "{instruction: 'GAP', instruction_type: 9, motor_num: 0, value: 0}"

# Response will show:
# output: 0 or 1 (switch state)
# result: true (success)
```

```bash
# Read right limit switch (AP 10)
ros2 service call /tmcl_custom_cmd adi_tmcl/srv/TmcCustomCmd \
  "{instruction: 'GAP', instruction_type: 10, motor_num: 0, value: 0}"
```

```bash
# Read left limit switch (AP 11)
ros2 service call /tmcl_custom_cmd adi_tmcl/srv/TmcCustomCmd \
  "{instruction: 'GAP', instruction_type: 11, motor_num: 0, value: 0}"
```

```bash
# Set max velocity to 3000 (AP 4)
ros2 service call /tmcl_custom_cmd adi_tmcl/srv/TmcCustomCmd \
  "{instruction: 'SAP', instruction_type: 4, motor_num: 0, value: 3000}"
```

## Troubleshooting

### Service Returns result: false

**Cause:** Invalid parameter number or motor not enabled

**Solution:**
- Check motor number is in `en_motors` parameter
- Verify parameter number exists for your board
- Some parameters are read-only (can't use SAP)

### Switch Always Reads 0

**Possible causes:**
1. Switch not connected
2. Wrong polarity (try inverting NO/NC)
3. Wrong parameter number

**Test:**
```bash
# Manually trigger switch and read multiple times
ros2 service call /tmcl_custom_cmd adi_tmcl/srv/TmcCustomCmd \
  "{instruction: 'GAP', instruction_type: 10, motor_num: 0, value: 0}"
```

### Switch Always Reads 1

**Cause:** Switch wired as NC (normally closed) instead of NO

**Solutions:**
- Swap to NO connection on switch
- Or invert logic in code: `active = (value == 0)`

## Reference Documents

- **TMCL Reference Manual**: Complete list of all axis/global parameters
- **TMCM6214 Manual**: Hardware-specific parameters and wiring
- Check firmware version - some parameters only available in newer versions

## Quick Parameter Lookup

**Need to find a parameter?**

```bash
# List all axis parameters for motor 0
for i in {0..255}; do
  ros2 service call /tmcl_custom_cmd adi_tmcl/srv/TmcCustomCmd \
    "{instruction: 'GAP', instruction_type: $i, motor_num: 0, value: 0}" \
    2>/dev/null | grep -q "result: true" && echo "AP $i exists"
done
```
