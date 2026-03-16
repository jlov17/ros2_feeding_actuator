#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray, Float32, Float32MultiArray
import time


class Characterisation(Node):
    def __init__(self):
        super().__init__('characterisation')

        self.topic_name = 'motor_cmd'
        self.pub = self.create_publisher(Int32MultiArray, self.topic_name, 10)
        
        # Publisher for motor speed parameters
        self.speed_pub = self.create_publisher(Float32MultiArray, '/motor_speed_params', 10)
        
        # Subscribe to force sensor
        self.force_sub = self.create_subscription(
            Float32, '/force', self.force_callback, 10)
        
        # Subscribe to motor positions
        self.motor_pos_sub = self.create_subscription(
            Int32MultiArray, '/motor_pos', self.motor_pos_callback, 10)
        
        # Track current force and positions
        self.current_force = 0.0
        self.force_readings = []
        self.current_positions = [0, 0, 0]  # [bell, gripper, x]

        self.syringe_diameter_mm = 6.52
        self.steps_per_rev = 200
        self.microsteps_per_step = 256
        self.lead_pitch_mm = 2.0

        self.bell_idle_ml = 0.5
        self.gripper_idle_ml = 0.5
        self.x_idle_mm = 10.0

        self.get_logger().info(
            "Characterisation node started.\n"
            "bell = bellow volume, gripper = gripper volume, x = translation."
        )

    def force_callback(self, msg):
        """Track force sensor reading"""
        self.current_force = msg.data
        self.force_readings.append(msg.data)

    def motor_pos_callback(self, msg):
        """Track motor positions"""
        self.current_positions = list(msg.data)

    def set_motor_speed(self, motor_id, vmax, amax, dmax, vstart=0, vstop=10):
        """
        Set speed parameters for a specific motor.
        
        Args:
            motor_id: Motor number (0=bell, 1=gripper, 2=x/translation)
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

    def _microsteps_per_mm(
        self, steps_per_rev: int, microsteps_per_step: int, lead_pitch_mm: float
    ) -> float:
        return (steps_per_rev * microsteps_per_step) / lead_pitch_mm

    def microsteps_for_volume_ml(self, target_volume_ml: float, steps_per_rev: int, microsteps_per_step: int, lead_pitch_mm: float) -> int:
       
        target_volume_mm3 = target_volume_ml * 1000.0
        radius_mm = self.syringe_diameter_mm / 2.0
        syringe_area_mm2 = 3.14159 * radius_mm * radius_mm
        plunger_travel_mm = target_volume_mm3 / syringe_area_mm2
        microsteps_per_mm = self._microsteps_per_mm(
            steps_per_rev,
            microsteps_per_step,
            lead_pitch_mm,
        )
        return round(plunger_travel_mm * microsteps_per_mm)
    
    

    def microsteps_for_distance_mm(self, distance_mm: float, steps_per_rev: int, microsteps_per_step: int, lead_pitch_mm: float) -> int:
       
        microsteps_per_mm = self._microsteps_per_mm(
            steps_per_rev,
            microsteps_per_step,
            lead_pitch_mm,
        )
        return round(distance_mm * microsteps_per_mm)



    def send_targets(self, bell_steps: int, gripper_steps: int, x_steps: int) -> None:
        msg = Int32MultiArray()
        msg.data = [int(bell_steps), int(gripper_steps), int(x_steps)]
        self.pub.publish(msg)

    def idle_targets(self) -> tuple[int, int, int]:
        bell_steps = self.microsteps_for_volume_ml(
            self.bell_idle_ml, self.steps_per_rev, self.microsteps_per_step, self.lead_pitch_mm
        )
        gripper_steps = self.microsteps_for_volume_ml(
            self.gripper_idle_ml, self.steps_per_rev, self.microsteps_per_step, self.lead_pitch_mm
        )
        x_steps = self.microsteps_for_distance_mm(
            self.x_idle_mm, self.steps_per_rev, self.microsteps_per_step, self.lead_pitch_mm
        )
        return bell_steps, gripper_steps, x_steps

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
                              current_x_mm: float, tolerance=0.02, max_iterations=200, 
                              step_size_mm=0.05, print_force=True):
        """
        Move translation motor (x) until force reaches target value.
        Commands motor to move toward home, monitors force in real-time, and stops when target reached.
        Uses SLOW speed profile for precise force control.
        
        Args:
            target_force: Target force value to reach
            bell_ml: Current bellow volume (held constant)
            gripper_ml: Current gripper volume (held constant)
            current_x_mm: Starting translation position
            tolerance: Acceptable force deviation
            max_iterations: Maximum force checks
            step_size_mm: Not used (kept for compatibility)
            print_force: Whether to print force readings continuously
        
        Returns:
            Final x position in mm (current position when force reached)
        """
        self.get_logger().info(f"Finding force balance: target={target_force:.2f}, tolerance=±{tolerance}")
        
        # Set SLOW speed for translation motor (motor 2) for precise force control
        self.get_logger().info("Setting SLOW speed for translation motor during force balance...")
        self.set_motor_speed(
            motor_id=2,      # Translation motor
            vmax=15000,      # Slow max velocity
            amax=3000,       # Gentle acceleration
            dmax=3000        # Gentle deceleration
        )
        
        # Command motor to move toward home (0mm) - it will move continuously
        bell_steps = self.microsteps_for_volume_ml(
            bell_ml, self.steps_per_rev, self.microsteps_per_step, self.lead_pitch_mm
        )
        gripper_steps = self.microsteps_for_volume_ml(
            gripper_ml, self.steps_per_rev, self.microsteps_per_step, self.lead_pitch_mm
        )
        x_steps = self.microsteps_for_distance_mm(
            0.0, self.steps_per_rev, self.microsteps_per_step, self.lead_pitch_mm
        )
        
        self.send_targets(bell_steps, gripper_steps, x_steps)
        
        # Monitor force continuously while motor is moving
        for i in range(max_iterations):
            rclpy.spin_once(self, timeout_sec=0.001)  # Very short timeout for fast response
            
            force_error = abs(self.current_force - target_force)
            
            if print_force:
                print(f"Force: {self.current_force:.3f}", flush=True)
            
            if force_error <= tolerance:
                # Force reached! Stop the motor by commanding current position
                current_x_steps = self.current_positions[2]
                self.send_targets(bell_steps, gripper_steps, current_x_steps)
                
                # Convert current position back to mm
                final_x_mm = current_x_steps / self._microsteps_per_mm(
                    self.steps_per_rev, self.microsteps_per_step, self.lead_pitch_mm
                )
                
                self.get_logger().info(f"✓ Force balanced at {self.current_force:.2f} (target: {target_force:.2f})")
                
                # Restore normal speed for translation motor
                self.get_logger().info("Restoring normal speed for translation motor...")
                self.set_motor_speed(
                    motor_id=2,
                    vmax=50000,   # Normal speed
                    amax=10000,
                    dmax=10000
                )
                
                return final_x_mm
            
            # No additional sleep - check as fast as possible
        
        # If we didn't reach target, stop motor at current position
        current_x_steps = self.current_positions[2]
        self.send_targets(bell_steps, gripper_steps, current_x_steps)
        
        final_x_mm = current_x_steps / self._microsteps_per_mm(
            self.steps_per_rev, self.microsteps_per_step, self.lead_pitch_mm
        )
        
        self.get_logger().warn(f"⚠ Force balance not achieved after {max_iterations} iterations")
        
        # Restore normal speed even if balance not achieved
        self.get_logger().info("Restoring normal speed for translation motor...")
        self.set_motor_speed(
            motor_id=2,
            vmax=50000,
            amax=10000,
            dmax=10000
        )
        
        return final_x_mm

    def run_characterisation_sequence(self):
        """
        Characterisation sequence for measuring actuator compliance.
        
        Loops through bellow volumes from 1.0ml down to 0.0ml in 0.1ml decrements.
        For each volume:
        1. Bellow inflates to volume
        2. Gripper inflates to 0.1ml (relative, 0.6ml total)
        3. Bellow deflates by 0.1ml (force increases)
        4. Translation moves to force balance (original zero force)
        5. Wait 3s, push forward 1mm, wait 1s, return to force balance
        6. Wait 1s, move back 1mm, wait 1s, return to force balance
        """
        self.get_logger().info("\n" + "="*60)
        self.get_logger().info("Starting Characterisation Sequence")
        self.get_logger().info("="*60)
        
        self.get_logger().warn(
        '⚠️  NOW CONNECT ROBOT'
    )
        
        input("\nPress Enter to start characterisation sequence...")
        
        # Record reference force before bellow inflates (should be near zero)
        rclpy.spin_once(self, timeout_sec=0.1)
        reference_force = self.current_force
        self.get_logger().info(f"\nReference force (balance): {reference_force:.3f}")
        
        # Loop through volumes from 1.0ml down to 0.1ml (in 0.1ml steps)
        volumes = [round(v, 1) for v in [1.0, 0.9, 0.8, 0.7, 0.6, 0.5, 0.4, 0.3, 0.2, 0.1]]
        
        for vol_idx, start_volume in enumerate(volumes, 1):
            deflated_volume = round(start_volume - 0.1, 1)
            
            self.get_logger().info("\n" + "#"*60)
            self.get_logger().info(f"Volume Iteration {vol_idx}/{len(volumes)}: {start_volume}ml -> {deflated_volume}ml")
            self.get_logger().info("#"*60)
            
            # Step 1: Inflate bellow to start volume
            self.get_logger().info(f"\n[Step 1] Inflating bellow to {start_volume} ml")
            bell_steps = self.microsteps_for_volume_ml(
                start_volume, self.steps_per_rev, self.microsteps_per_step, self.lead_pitch_mm
            )
            gripper_steps = self.microsteps_for_volume_ml(
                0.5, self.steps_per_rev, self.microsteps_per_step, self.lead_pitch_mm
            )
            x_steps = self.microsteps_for_distance_mm(
                10.0, self.steps_per_rev, self.microsteps_per_step, self.lead_pitch_mm
            )
            self.send_targets(bell_steps, gripper_steps, x_steps)
            self.wait_for_position(bell_steps, gripper_steps, x_steps)
            
            # Step 2: Inflate gripper by 0.1ml (relative from idle 0.5ml = 0.6ml total)
            self.get_logger().info("\n[Step 2] Inflating gripper by 0.1 ml (to 0.6 ml total)")
            gripper_steps = self.microsteps_for_volume_ml(
                0.6, self.steps_per_rev, self.microsteps_per_step, self.lead_pitch_mm
            )
            self.send_targets(bell_steps, gripper_steps, x_steps)
            self.wait_for_position(bell_steps, gripper_steps, x_steps)
            
            # Step 3: Deflate bellow by 0.1ml (force increases)
            self.get_logger().info(f"\n[Step 3] Deflating bellow to {deflated_volume} ml (force will increase)")
            bell_steps = self.microsteps_for_volume_ml(
                deflated_volume, self.steps_per_rev, self.microsteps_per_step, self.lead_pitch_mm
            )
            self.send_targets(bell_steps, gripper_steps, x_steps)
            self.wait_for_position(bell_steps, gripper_steps, x_steps)
            
            rclpy.spin_once(self, timeout_sec=0.1)
            self.get_logger().info(f"Force after deflation: {self.current_force:.2f}")
            
            # Step 4: Move to force balance (back to reference force)
            # This now uses SLOW speed automatically
            self.get_logger().info("\n[Step 4] Moving translation to force balance (using SLOW speed)")
            current_x_mm = 10.0
            balance_position = self.move_to_force_balance(
                target_force=reference_force, 
                bell_ml=deflated_volume, 
                gripper_ml=0.6, 
                current_x_mm=current_x_mm,
                print_force=True
            )
            
            # Wait 3 seconds before pushing in
            self.get_logger().info("Waiting 3 seconds...")
            time.sleep(3.0)
            
            # Step 5: Push forward 1mm and return to balance position
            self.get_logger().info("\n[Step 5] Push forward 1mm")
            forward_pos = balance_position + 1.0
            bell_steps = self.microsteps_for_volume_ml(
                deflated_volume, self.steps_per_rev, self.microsteps_per_step, self.lead_pitch_mm
            )
            gripper_steps = self.microsteps_for_volume_ml(
                0.6, self.steps_per_rev, self.microsteps_per_step, self.lead_pitch_mm
            )
            x_steps = self.microsteps_for_distance_mm(
                forward_pos, self.steps_per_rev, self.microsteps_per_step, self.lead_pitch_mm
            )
            self.send_targets(bell_steps, gripper_steps, x_steps)
            self.wait_for_position(bell_steps, gripper_steps, x_steps)
            
            # Wait 1 second after pushing in
            self.get_logger().info("Waiting 1 second...")
            time.sleep(1.0)
            
            # Return to balance position
            self.get_logger().info("Returning to balance position")
            x_steps = self.microsteps_for_distance_mm(
                balance_position, self.steps_per_rev, self.microsteps_per_step, self.lead_pitch_mm
            )
            self.send_targets(bell_steps, gripper_steps, x_steps)
            self.wait_for_position(bell_steps, gripper_steps, x_steps)
            
            # Wait 1 second before pushing out
            self.get_logger().info("Waiting 1 second...")
            time.sleep(1.0)
            
            # Step 6: Move back 1mm and return to balance position
            self.get_logger().info("\n[Step 6] Move back 1mm")
            back_pos = balance_position - 1.0
            x_steps = self.microsteps_for_distance_mm(
                back_pos, self.steps_per_rev, self.microsteps_per_step, self.lead_pitch_mm
            )
            self.send_targets(bell_steps, gripper_steps, x_steps)
            self.wait_for_position(bell_steps, gripper_steps, x_steps)
            
            # Wait 1 second after pushing out
            self.get_logger().info("Waiting 1 second...")
            time.sleep(1.0)
            
            # Return to balance position
            self.get_logger().info("Returning to balance position")
            x_steps = self.microsteps_for_distance_mm(
                balance_position, self.steps_per_rev, self.microsteps_per_step, self.lead_pitch_mm
            )
            self.send_targets(bell_steps, gripper_steps, x_steps)
            self.wait_for_position(bell_steps, gripper_steps, x_steps)
            
            current_x_mm = balance_position
            
            self.get_logger().info("\n" + "="*60)
            self.get_logger().info(f"Volume Iteration {vol_idx} Complete")
            self.get_logger().info(f"Final position: bell={deflated_volume}ml, gripper=0.6ml, x={current_x_mm:.2f}mm")
            self.get_logger().info("="*60 + "\n")
        
        self.get_logger().info("\n" + "#"*60)
        self.get_logger().info("ALL CHARACTERISATION COMPLETE")
        self.get_logger().info("#"*60 + "\n")


def main():
    rclpy.init()
    node = Characterisation()
    
    node.get_logger().warn(
        '⚠️  DO NOT CONNECT ROBOT YET'
    )

    try:
        # Move to idle first
        bell_steps, gripper_steps, x_steps = node.idle_targets()
        input(
            "\nMove to idle position (bell=0.5ml, gripper=0.5ml, x=10mm). Press Enter to send... "
        )
        node.send_targets(bell_steps, gripper_steps, x_steps)
        node.wait_for_position(bell_steps, gripper_steps, x_steps)
        
        # Now prompt for characterisation sequence
        node.run_characterisation_sequence()
        
    except KeyboardInterrupt:
        node.get_logger().info("\nInterrupted by user.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
