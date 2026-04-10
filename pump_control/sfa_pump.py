#!/usr/bin/env python3
import sys
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Int32MultiArray, Float32, Float32MultiArray
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
import math

from pump_control.motor_config import NORMAL_SPEED


class PumpNode(Node):
    def __init__(self):
        super().__init__('sfa_pump')
        
        # Transient-local QoS so late subscribers (e.g. launch watchdog) still receive the signal
        latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        # Publishers to ESP32
        self.home_pub = self.create_publisher(Bool, '/pump/home', 10)
        self.motor_cmd_pub = self.create_publisher(Int32MultiArray, 'motor_cmd', 10)
        self.speed_pub = self.create_publisher(Float32MultiArray, '/motor_speed_params', 10)

        # Readiness signal for launch coordination
        self.ready_pub = self.create_publisher(Bool, '/pump_ready', latched_qos)
        
        # Subscribers from ESP32
        self.status_sub = self.create_subscription(
            Bool, '/pump/status', self.status_callback, 10)
        self.motor_pos_sub = self.create_subscription(
            Int32MultiArray, '/motor_pos', self.motor_pos_callback, 10)
        self.force_sub = self.create_subscription(
            Float32, '/force', self.force_callback, 10)
        
        # State tracking
        self.homing_complete = False
        self.flushed = False  # Local flag - prevents operations until flushing is complete
        
        # Number of motors (matches ESP32 NUM_MOTORS)
        self.num_motors = 3
        
        # Position tracking using lists for efficiency
        self.home_positions = [0] * self.num_motors  # Positions after homing where 0 was set
        self.motor_positions = [0] * self.num_motors  # Current motor positions
        self.force_reading = 0.0  # Force sensor reading in Newtons
        
        # Flush parameters
        self.flush_volume_ml = 1.0  # Volume to flush forward
        self.syringe_diameter_mm = 6.52
        
        # Motor configuration (m0 and m1 are identical syringes)
        self.steps_per_rev = 200
        self.microsteps_per_step = 256
        self.lead_pitch_mm = 2.0
        
        self.get_logger().info('Pump node started')
    
    def status_callback(self, msg):
        """Receive homing status from ESP32"""
        if msg.data and not self.homing_complete:
            self.homing_complete = True
            self.get_logger().info('✓ Homing complete!')
            for motor_id in range(self.num_motors):
                self.set_motor_speed(motor_id=motor_id, **NORMAL_SPEED)
    
    def motor_pos_callback(self, msg):
        """Track all motor positions from Int32MultiArray"""
        for i in range(min(len(msg.data), self.num_motors)):
            self.motor_positions[i] = msg.data[i]
    
    def force_callback(self, msg):
        """Track force sensor reading"""
        self.force_reading = msg.data

    def set_motor_speed(self, motor_id: int, vmax: int, amax: int, dmax: int,
                        vstart: int = 0, vstop: int = 10):
        """Publish speed parameters to a single motor."""
        msg = Float32MultiArray()
        msg.data = [float(motor_id), float(vmax), float(amax), float(dmax),
                    float(vstart), float(vstop)]
        self.speed_pub.publish(msg)
        self.get_logger().info(f'Motor {motor_id}: VMAX={vmax}, AMAX={amax}, DMAX={dmax}')
    
    def start_homing(self):
        """Trigger homing sequence on ESP32"""
        # Wait until the ESP32 micro-ROS client has connected and subscribed
        self.get_logger().info('Waiting for ESP32 to connect...')
        while self.home_pub.get_subscription_count() == 0:
            rclpy.spin_once(self, timeout_sec=0.5)
        self.get_logger().info('ESP32 connected — sending homing command.')
        msg = Bool()
        msg.data = True
        self.home_pub.publish(msg)
        self.homing_complete = False
        self.flushed = False  # Reset flushed status
        
    def microsteps_for_volume_ml(self, target_volume_ml: float) -> int:
        """Convert volume in ml to microsteps for syringe motors"""
        target_volume_mm3 = target_volume_ml * 1000.0
        syringe_area_mm2 = math.pi * (self.syringe_diameter_mm / 2.0) ** 2
        linear_distance_mm = target_volume_mm3 / syringe_area_mm2
        microsteps_per_mm = (self.steps_per_rev * self.microsteps_per_step) / self.lead_pitch_mm
        microsteps = int(linear_distance_mm * microsteps_per_mm)
        return microsteps
    
    def send_motor_command(self, target_positions: list):
        """Send motor command to ESP32"""
        msg = Int32MultiArray()
        msg.data = target_positions[:self.num_motors]
        self.motor_cmd_pub.publish(msg)
        positions_str = ', '.join([f'm{i}={pos}' for i, pos in enumerate(target_positions[:self.num_motors])])
        self.get_logger().info(f'Sent motor command: {positions_str}')
    
    def flush_forward(self):
        """Flush all motors forward by flush_volume_ml, returns target positions"""
        self.get_logger().info(f'Flushing forward {self.flush_volume_ml} ml...')
        flush_steps = self.microsteps_for_volume_ml(self.flush_volume_ml)
        self.get_logger().info(f'Flush steps calculated: {flush_steps}')
        # Move forward (positive direction) from current position for all motors
        target_positions = [pos + flush_steps for pos in self.motor_positions]
        targets_str = ', '.join([f'm{i}={pos}' for i, pos in enumerate(target_positions)])
        self.get_logger().info(f'Target positions: {targets_str}')
        self.send_motor_command(target_positions)
        return target_positions
    
    def retract_to_home(self):
        """Retract all motors back to home position (where 0 was set after homing)"""
        self.get_logger().info('Retracting to home position...')
        self.send_motor_command(self.home_positions)


def prompt_flush_sequence(node):
    """Handle the flush prompting sequence after homing"""
    # Wait for homing to complete
    node.get_logger().info('Homing...')
    while not node.homing_complete:
        rclpy.spin_once(node, timeout_sec=0.1)
    
    # Wait a bit to ensure position updates are received from ESP32
    for _ in range(10):  # Wait up to 1 second for position sync
        rclpy.spin_once(node, timeout_sec=0.1)
    
    # Log motor positions after homing
    positions_str = ', '.join([f'm{i}={pos}' for i, pos in enumerate(node.motor_positions)])
    node.get_logger().info(f'Motor positions after homing: {positions_str}')
    
    # Save home positions (should be 0 after homing)
    node.home_positions = node.motor_positions.copy()
    positions_str = ', '.join([f'm{i}={pos}' for i, pos in enumerate(node.home_positions)])
    node.get_logger().info(f'Saving home positions: {positions_str}')
    
    # Send command to stay at current position (prevents drift from stale commands)
    node.get_logger().info('Locking motors at home position...')
    node.send_motor_command(node.home_positions)
    
    # Wait a bit to ensure command is processed
    for _ in range(5):
        rclpy.spin_once(node, timeout_sec=0.1)
    
    node.get_logger().info('\n' + '='*50)
    node.get_logger().info('Starting flush sequence...')
    positions_str = ', '.join([f'm{i}={pos}' for i, pos in enumerate(node.motor_positions)])
    node.get_logger().info(f'Current positions: {positions_str}')
    node.get_logger().info('='*50 + '\n')
    
    # Prompt 1: Ask if user wants to flush
    while True:
        with open('/dev/tty', 'w') as tty_out:
            tty_out.write(f"Do you want to flush {node.flush_volume_ml} ml? (Y/N): ")
            tty_out.flush()
        with open('/dev/tty', 'r') as tty_in:
            response = tty_in.readline().strip().upper()
        if response in ['Y', 'YES']:
            node.get_logger().info('User selected YES - preparing to flush...')
            positions_str = ', '.join([f'm{i}={pos}' for i, pos in enumerate(node.motor_positions)])
            node.get_logger().info(f'Current positions before flush: {positions_str}')
            
            # Flush forward and get the actual targets that were sent
            target_positions = node.flush_forward()
            
            # Wait for motors to reach target positions
            node.get_logger().info('Waiting for motors to reach target positions...')
            targets_str = ', '.join([f'm{i}={pos}' for i, pos in enumerate(target_positions)])
            node.get_logger().info(f'Targets: {targets_str}')
            tolerance = 1000  # Position tolerance in microsteps
            
            while True:
                rclpy.spin_once(node, timeout_sec=0.1)
                
                # Check if all motors reached their targets
                diffs = [abs(node.motor_positions[i] - target_positions[i]) for i in range(node.num_motors)]
                all_done = all(diff < tolerance for diff in diffs)
                
                if all_done:
                    node.get_logger().info(f'✓ All motors reached flush position!')
                    final_str = ', '.join([f'm{i}={node.motor_positions[i]}' for i in range(node.num_motors)])
                    node.get_logger().info(f'Final positions: {final_str}')
                    break
            
            # Prompt 2: Ask to retract
            with open('/dev/tty', 'w') as tty_out:
                tty_out.write("\nFlush complete. Press ENTER to retract to home position...")
                tty_out.flush()
            with open('/dev/tty', 'r') as tty_in:
                tty_in.readline()
            node.retract_to_home()
            
            # Wait for retract to complete
            node.get_logger().info('Waiting for retract to complete...')
            while True:
                rclpy.spin_once(node, timeout_sec=0.1)
                
                # Check if all motors reached home
                home_diffs = [abs(node.motor_positions[i] - node.home_positions[i]) for i in range(node.num_motors)]
                all_home = all(diff < tolerance for diff in home_diffs)
                
                if all_home:
                    node.get_logger().info('✓ All motors returned to home!')
                    positions_str = ', '.join([f'm{i}={pos}' for i, pos in enumerate(node.motor_positions)])
                    node.get_logger().info(f'Motor positions after retract: {positions_str}')
                    break
            
            node.flushed = True
            node.get_logger().info('\n✓ Flush sequence complete! Pump is ready for operations.')
            break
            
        elif response in ['N', 'NO']:
            node.flushed = True
            node.get_logger().info('\n✓ Flush skipped. Pump is ready for operations.')
            break
        else:
            print("Please enter Y or N")
    
    node.get_logger().info(f'Flushed status: {node.flushed}')
    node.get_logger().info('Pump is ready for operations.\n')

    # Signal readiness to any listeners (launch file watchdog, other nodes)
    ready_msg = Bool()
    ready_msg.data = True
    node.ready_pub.publish(ready_msg)


def main(args=None):
    rclpy.init(args=args)
    node = PumpNode()
    
    # Trigger homing on startup
    node.start_homing()
    
    # Run flush sequence after homing
    prompt_flush_sequence(node)
    
    # Continue spinning to handle callbacks and keep node alive
    node.get_logger().info('Pump node running. Press Ctrl+C to exit.')
    rclpy.spin(node)
    
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
