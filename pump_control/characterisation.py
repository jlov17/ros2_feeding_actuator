#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray, Float32, Float32MultiArray
import time
import subprocess
from datetime import datetime
from pathlib import Path

from pump_control.motor_config import SLOW_SPEED
from pump_control.motor_utils import ml_to_steps, mm_to_steps, steps_to_mm


class Characterisation(Node):
    

    BELL_IDLE_ML       = 0.5
    GRIPPER_IDLE_ML    = 0.5
    X_IDLE_MM          = 5.0
    GRIPPER_INFLATE_ML = 0.12 

    def __init__(self):
        super().__init__('characterisation')

        self.topic_name = 'motor_cmd'
        self.pub = self.create_publisher(Int32MultiArray, self.topic_name, 10)
        
        # Publisher for motor speed parameters
        self.speed_pub = self.create_publisher(Float32MultiArray, '/motor_speed_params', 10)

        self._bag_process = None  # rosbag subprocess handle
        
        # Subscribe to force sensor
        self.force_sub = self.create_subscription(
            Float32, '/force', self.force_callback, 10)
        
        # Subscribe to pressure sensor
        self.pressure_sub = self.create_subscription(
            Float32, '/pressure', self.pressure_callback, 10)
        
        # Subscribe to motor positions
        self.motor_pos_sub = self.create_subscription(
            Int32MultiArray, '/motor_pos', self.motor_pos_callback, 10)
        
        self.current_force = 0.0
        self.current_pressure = 0.0
        self.current_positions = [0, 0, 0]  # [bell, gripper, x]

        self.get_logger().info("Characterisation node started.")

    def force_callback(self, msg):
        self.current_force = msg.data

    def pressure_callback(self, msg):
        self.current_pressure = msg.data

    def motor_pos_callback(self, msg):
        self.current_positions = list(msg.data)

    def start_recording(self, bag_name: str = None):
        """Start ros2 bag record in a background subprocess."""
        # Default save location: ./characterisation_data in the current working directory
        default_dir = Path.cwd() / "characterisation_data"
        default_dir.mkdir(parents=True, exist_ok=True)
        
        if bag_name is None:
            bag_name = f"charac_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
        
        # If bag_name is just a name (not a path), put it in default_dir
        bag_path = Path(bag_name)
        if not bag_path.is_absolute() and len(bag_path.parts) == 1:
            bag_path = default_dir / bag_name
        bag_path = bag_path.expanduser().resolve()
        
        topics = ['/force', '/pressure', '/motor_pos']
        cmd = ['ros2', 'bag', 'record', '-o', str(bag_path)] + topics
        self._bag_process = subprocess.Popen(
            cmd,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        time.sleep(0.25)  # Let recorder subscribe before movement starts.
        self.get_logger().info(f"Recording bag: {bag_path}")

    def stop_recording(self):
        """Stop the rosbag subprocess."""
        if self._bag_process is not None:
            self._bag_process.terminate()
            self._bag_process.wait()
            self._bag_process = None
            self.get_logger().info("Bag recording stopped.")

    def set_motor_speed(self, motor_id, vmax, amax, dmax, vstart=0, vstop=10):
        """
        Set speed parameters for a specific motor.
        
        Args:
            motor_id: Motor number (0=bell, 1=gripper, 2=translation)
            vmax: Maximum velocity (steps/s)
            amax: Acceleration (steps/s²)
            dmax: Deceleration (steps/s²)
            vstart: Starting velocity (default 0)
            vstop: Stop velocity (default 10)
        """
        msg = Float32MultiArray()
        msg.data = [
            float(motor_id),
            float(vmax),
            float(amax),
            float(dmax),
            float(vstart),
            float(vstop)
        ]
        self.speed_pub.publish(msg)
        self.get_logger().info(f'Motor {motor_id}: VMAX={vmax}, AMAX={amax}, DMAX={dmax}')
        time.sleep(0.15)  # Brief delay to ensure speed params are received

    def send_targets(self, bell_steps: int, gripper_steps: int, x_steps: int) -> None:
        msg = Int32MultiArray()
        msg.data = [int(bell_steps), int(gripper_steps), int(x_steps)]
        self.pub.publish(msg)

    def wait_for_position(self, target_bell: int, target_gripper: int, target_x: int, tolerance=5):
        """Wait until motors reach target positions within tolerance"""
        while True:
            rclpy.spin_once(self, timeout_sec=0.01)
            
            bell_reached = abs(self.current_positions[0] - target_bell) <= tolerance
            gripper_reached = abs(self.current_positions[1] - target_gripper) <= tolerance
            x_reached = abs(self.current_positions[2] - target_x) <= tolerance
            
            if bell_reached and gripper_reached and x_reached:
                break
            
            time.sleep(0.01)

    def move_to_force_balance(self, target_force: float, bell_ml: float, gripper_ml: float,
                              tolerance: float = 0.02, timeout_sec: float = 120.0):
        """
        Move translation motor (x) until force reaches target value.
        Commands motor toward home, monitors force in real-time, stops when target reached.
        Only prints force when the value actually changes.

        Returns:
            Final x position in mm (current position when force reached)
        """
        self.get_logger().info(f"Finding force balance: target={target_force:.2f}, tolerance=±{tolerance}")

        bell_steps    = ml_to_steps(bell_ml)
        gripper_steps = ml_to_steps(gripper_ml)
        x_steps       = mm_to_steps(0.0)

        self.send_targets(bell_steps, gripper_steps, x_steps)

        last_printed_force = None
        deadline = time.time() + timeout_sec

        while time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.005)

            force_error = abs(self.current_force - target_force)

            rounded = round(self.current_force, 3)
            if rounded != last_printed_force:
                x_mm = steps_to_mm(self.current_positions[2])
                print(f"  Force: {rounded:.3f}  x={x_mm:.2f}mm", flush=True)
                last_printed_force = rounded

            if force_error <= tolerance:
                current_x_steps = self.current_positions[2]
                self.send_targets(bell_steps, gripper_steps, current_x_steps)

                final_x_mm = steps_to_mm(current_x_steps)

                self.get_logger().info(
                    f"✓ Force balanced at {self.current_force:.3f} (target: {target_force:.2f}) x={final_x_mm:.2f}mm"
                )
                return final_x_mm

        # Timeout - stop motor at current position
        current_x_steps = self.current_positions[2]
        self.send_targets(bell_steps, gripper_steps, current_x_steps)

        final_x_mm = steps_to_mm(current_x_steps)

        self.get_logger().warn(f"⚠ Force balance not achieved within {timeout_sec:.0f}s timeout")
        return final_x_mm

    def run_characterisation_sequence(self):
        """
        Characterisation sequence for measuring actuator transmission and stiffness.
        
        Loops through bellow volumes from 1.0ml down to 0.1ml in 0.1ml decrements.
        For each volume:
        1. Bellow inflates to volume
        2. Gripper inflates to 0.6ml total
        3. Wait 3s, push forward 1mm, wait 1s, return to start position
        4. Wait 1s, move back 1mm, wait 1s, return to start position
        
        One rosbag per volume records /force, /pressure, and /motor_pos during push-in/push-out.
        """
     
        self.get_logger().info("Starting Characterisation Sequence")
        self.get_logger().warn('⚠️  NOW CONNECT ROBOT')
        
        input("\nPress Enter to start characterisation sequence...")
        
        for motor_id in range(3):
            self.set_motor_speed(motor_id=motor_id, **SLOW_SPEED)
        
        # Loop through volumes from 1.0ml down to 0.1ml (in 0.1ml steps)
        volumes = [round(v, 1) for v in [1.0, 0.9, 0.8, 0.7, 0.6, 0.5, 0.4, 0.3, 0.2, 0.1]]
        
        for vol_idx, volume in enumerate(volumes, 1):
            self.get_logger().info(f"Volume Iteration {vol_idx}/{len(volumes)}: {volume}ml")

            # Step 1: Inflate bellow to target volume
            self.get_logger().info(f"\n[Step 1] Inflating bellow to {volume} ml")
            bell_steps    = ml_to_steps(volume)
            gripper_steps = ml_to_steps(self.GRIPPER_IDLE_ML)
            x_steps       = mm_to_steps(self.X_IDLE_MM)
            self.send_targets(bell_steps, gripper_steps, x_steps)
            self.wait_for_position(bell_steps, gripper_steps, x_steps)
            
            # Step 2: Inflate gripper
            gripper_total = self.GRIPPER_IDLE_ML + self.GRIPPER_INFLATE_ML
            self.get_logger().info(f"\n[Step 2] Inflating gripper to {gripper_total} ml")
            gripper_steps = ml_to_steps(gripper_total)
            self.send_targets(bell_steps, gripper_steps, x_steps)
            self.wait_for_position(bell_steps, gripper_steps, x_steps)
            
            # Wait 3 seconds before pushing
            time.sleep(3.0)

            # Start recording - captures force, pressure, and displacement
            bag_name = f"charac_{datetime.now().strftime('%Y%m%d_%H%M%S')}_vol{volume:.1f}ml_push"
            self.start_recording(bag_name)
            
            # Step 3: Push forward 1mm and return to start position
            self.get_logger().info("\n[Step 3] Push forward 1mm")
            bell_steps    = ml_to_steps(volume)
            gripper_steps = ml_to_steps(gripper_total)
            x_steps       = mm_to_steps(self.X_IDLE_MM + 1.0)
            self.send_targets(bell_steps, gripper_steps, x_steps)
            self.wait_for_position(bell_steps, gripper_steps, x_steps)
            
            time.sleep(1.0)
            
            # Return to start position
            self.get_logger().info("Returning to start position")
            x_steps = mm_to_steps(self.X_IDLE_MM)
            self.send_targets(bell_steps, gripper_steps, x_steps)
            self.wait_for_position(bell_steps, gripper_steps, x_steps)

            time.sleep(1.0)

            # Step 4: Move back 1mm and return to start position
            self.get_logger().info("\n[Step 4] Move back 1mm")
            x_steps = mm_to_steps(self.X_IDLE_MM - 1.0)
            self.send_targets(bell_steps, gripper_steps, x_steps)
            self.wait_for_position(bell_steps, gripper_steps, x_steps)

            time.sleep(1.0)

            # Return to start position
            self.get_logger().info("Returning to start position")
            x_steps = mm_to_steps(self.X_IDLE_MM)
            self.send_targets(bell_steps, gripper_steps, x_steps)
            self.wait_for_position(bell_steps, gripper_steps, x_steps)
            
            # Stop recording
            current_x_mm = self.X_IDLE_MM
            self.stop_recording()
            
            self.get_logger().info("\n" + "="*60)
            self.get_logger().info(f"Volume Iteration {vol_idx} Complete")
            self.get_logger().info(f"Final position: bell={volume}ml, gripper={self.GRIPPER_IDLE_ML + self.GRIPPER_INFLATE_ML}ml, x={current_x_mm:.2f}mm")
            self.get_logger().info(f"Bag contains data for both transmission (f-p) and stiffness (f-x) analysis")
            self.get_logger().info("="*60 + "\n")
        
        self.get_logger().info(f"\n{'#'*60}")
        self.get_logger().info("ALL CHARACTERISATION COMPLETE")
        self.get_logger().info('#'*60 + "\n")


def main():
    rclpy.init()
    node = Characterisation()
    
    node.get_logger().warn(
        '⚠️  DO NOT CONNECT ROBOT YET'
    )

    try:
        bell    = ml_to_steps(node.BELL_IDLE_ML)
        gripper = ml_to_steps(node.GRIPPER_IDLE_ML)
        x       = mm_to_steps(node.X_IDLE_MM)
        input(f"\nMove to idle (bell={node.BELL_IDLE_ML}ml, gripper={node.GRIPPER_IDLE_ML}ml, x={node.X_IDLE_MM}mm). Press Enter to send... ")
        node.send_targets(bell, gripper, x)
        node.wait_for_position(bell, gripper, x)
        
        # Now prompt for characterisation sequence
        node.run_characterisation_sequence()
        
    except KeyboardInterrupt:
        node.get_logger().info("\nInterrupted by user.")
        node.stop_recording()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
