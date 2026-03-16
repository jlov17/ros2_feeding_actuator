# Pump Flush Sequence Documentation

## Overview

The pump node includes a mandatory flush sequence that runs after homing. This ensures the pump system is properly primed before any operations can be performed. A flag system prevents other nodes from running until the flush sequence is complete.

## How It Works

### 1. Homing and Flush Sequence

When you start the pump node:

```bash
ros2 run pump_control pump_node
```

The following sequence occurs:

1. **Homing**: Motors move to home position and set position to 0
2. **Flush Prompt**: After homing completes, you'll see:
   ```
   ==================================================
   Homing complete! Starting flush sequence...
   ==================================================
   
   Do you want to flush 1.0 ml? (Y/N):
   ```

3. **Two Options**:
   - **Option A - Flush (Y/Yes)**:
     - Both motors (m0 and m1) flush forward by 1.0 ml
     - System prompts: `Flush complete. Press ENTER to retract to home position...`
     - Motors retract back to home position (0)
     - Status set to "flushed"
   
   - **Option B - Skip Flush (N/No)**:
     - Flush is skipped
     - Status immediately set to "flushed"

4. **Ready**: Once complete, other nodes can query the pump's flushed status via service

### 2. Flushed Status Service

The pump node provides a service to check its flushed status:

```
Service: /pump/check_flushed
Type: pump_control/CheckFlushed
Request: (empty)
Response: bool flushed
```

**All other nodes must call this service to check status before running operations.**

## Configuration

### Flush Volume

The flush volume can be changed by modifying the variable in [pump_node.py](pump_node.py):

```python
# Flush parameters
self.flush_volume_ml = 1.0  # Change this value to adjust flush volume
```

### Motor Configuration

If your motor setup differs, adjust these parameters:

```python
# Motor configuration (m0 and m1 are identical syringes)
self.steps_per_rev = 200
self.microsteps_per_step = 256
self.lead_pitch_mm = 1.0
self.syringe_diameter_mm = 6.52
```

## Usage in Other Nodes

All operation nodes (characterisation, exp1, etc.) now check for flushed status:

### Automatic Check (Recommended)

The existing nodes already include this check. When you run them:

```bash
ros2 run pump_control characterisation
```

If the pump isn't flushed yet, you'll see:
```
Checking if pump has been flushed...
❌ ERROR: Pump must complete flush sequence before running characterisation.
   Please run pump_node first and complete the flush prompts.
```

### Creating New Nodes

To add flush checking to your own nodes:

```python
from pump_control.srv import CheckFlushed

class YourNode(Node):
    def __init__(self):
        super().__init__('your_node')
        
        # Create service client
        self.check_flushed_client = self.create_client(
            CheckFlushed, '/pump/check_flushed')
    
    def check_if_flushed(self):
        """Call service to check if pump has been flushed"""
        if not self.check_flushed_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error('Pump node service not available!')
            return False
        
        request = CheckFlushed.Request()
        future = self.check_flushed_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        
        if future.done():
            try:
                response = future.result()
                return response.flushed
            except Exception as e:
                self.get_logger().error(f'Service call failed: {e}')
                return False
        return False

def main():
    rclpy.init()
    node = YourNode()
    
    # Check before running operations
    if not node.check_if_flushed():
        node.get_logger().error('❌ ERROR: Pump must be flushed first!')
        return
    
    # Your operations here...
```

## Workflow

### Standard Operation Workflow

1. **Start pump node and complete flush**:
   ```bash
   # Terminal 1
   ros2 run pump_control pump_node
   # Answer prompts: Y -> ENTER (or N to skip)
   ```

2. **Run other operations** (they will now work):
   ```bash
   # Terminal 2
   ros2 run pump_control characterisation
   
   # Terminal 3
   ros2 run pump_control exp1
   ```

### Emergency Reset

If you need to re-home and re-flush:

1. Stop the pump_node (Ctrl+C)
2. Restart it - it will re-run homing and flush sequence
3. Complete the prompts again

## Modified Nodes

The following nodes have been updated:

- [pump_node.py](pump_node.py) - Main pump controller with flush sequence and service
- [characterisation.py](characterisation.py) - Checks flushed status via service before running

## Services

### Provided by pump_node

| Service | Type | Description |
|---------|------|-------------|
| `/pump/check_flushed` | `pump_control/CheckFlushed` | Returns whether pump has completed flush sequence |

### Topics

| Topic | Type | Direction | Description |
|-------|------|-----------|-------------|
| `/pump/home` | `std_msgs/Bool` | Published by pump_node | Home command to ESP32 |
| `motor_cmd` | `std_msgs/Int32MultiArray` | Published by pump_node | Motor position commands |
| `/pump/status` | `std_msgs/Bool` | Subscribed by pump_node | Homing status from ESP32 |
| `/motor_pos` | `std_msgs/Int32MultiArray` | Subscribed by pump_node | Current motor positions |

## Troubleshooting

**Q: Other nodes say pump isn't flushed but I completed the sequence**

A: Make sure pump_node is still running. The service only works while the node is active.

**Q: Service call times out**

A: Ensure pump_node is running: `ros2 run pump_control pump_node`

**Q: Can I change the flush volume?**

A: Yes, edit `self.flush_volume_ml = 1.0` in [pump_node.py](pump_node.py)

**Q: What if I don't want to flush?**

A: Answer 'N' to the prompt. The system will still mark the pump as flushed and allow operations.

**Q: The motors didn't move during flush**

A: Check your ESP32 connection and verify the `motor_cmd` topic is being received by the ESP32.

**Q: How do I test the service manually?**

A: Use command line: `ros2 service call /pump/check_flushed pump_control/srv/CheckFlushed`
