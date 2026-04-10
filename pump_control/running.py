#!/usr/bin/env python3
import threading
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray, Float32MultiArray, String
import time

from pump_control.motor_config import SLOW_SPEED
from pump_control.motor_utils import ml_to_steps


class RunningNode(Node):
    """
    Motor mapping:
        M0 = bellow
        M1 = back gripper
        M2 = front gripper

    Idle volume for all motors: 0.5 ml
    Gripped volume:             0.6 ml (+0.1 ml from idle)
    Bellow inflate:             1.0 ml
    Bellow deflate:             0.3 ml
    """

    IDLE_ML    = 0.5
    GRIPPED_ML = 0.6
    BELLOW_FULL_ML   = 1.0
    BELLOW_DEFLATED_ML = 0.3

    # Motor indices
    M_BELLOW     = 0
    M_BACK_GRIP  = 1
    M_FRONT_GRIP = 2

    def __init__(self):
        super().__init__('running')

        self.pub = self.create_publisher(Int32MultiArray, 'motor_cmd', 10)
        self.speed_pub = self.create_publisher(Float32MultiArray, '/motor_speed_params', 10)
        self.status_pub = self.create_publisher(String, '/run_status', 10)
        self.motor_pos_sub = self.create_subscription(Int32MultiArray, '/motor_pos', self._motor_pos_callback, 10)
        self.create_subscription(String, '/run_cmd', self._cmd_callback, 10)

        self.current_positions = [0, 0, 0]
        self._cmd_ml = [self.IDLE_ML, self.IDLE_ML, self.IDLE_ML]
        self._busy = False
        self._cycle_count = 0

        self.get_logger().info("Running node started.")
        self.get_logger().info("Publish to /run_cmd: 'idle' | 'insert' | 'retract'")

    def _motor_pos_callback(self, msg):
        self.current_positions = list(msg.data)

    def _cmd_callback(self, msg: String):
        cmd = msg.data.strip().lower()
        if self._busy:
            self.get_logger().warn(f"Busy — ignoring command '{cmd}'")
            return
        if cmd == 'idle':
            threading.Thread(target=self._exec_idle, daemon=True).start()
        elif cmd == 'insert':
            threading.Thread(target=self._exec_insert, daemon=True).start()
        elif cmd == 'retract':
            threading.Thread(target=self._exec_retract, daemon=True).start()
        else:
            self.get_logger().warn(f"Unknown command '{cmd}'. Use: idle | insert | retract")

    def _publish_status(self, busy: bool):
        msg = String()
        msg.data = 'busy' if busy else 'idle'
        self.status_pub.publish(msg)

    def _exec_idle(self):
        self._busy = True
        self._publish_status(True)
        for motor_id in range(3):
            self._set_motor_speed(motor_id=motor_id, **SLOW_SPEED)
        self.go_to_idle()
        self._busy = False
        self._publish_status(False)

    def _exec_insert(self):
        self._busy = True
        self._publish_status(True)
        for motor_id in range(3):
            self._set_motor_speed(motor_id=motor_id, **SLOW_SPEED)
        self._cycle_count += 1
        self.get_logger().info(f"--- Insert cycle {self._cycle_count} ---")
        self.run_cycle()
        self._busy = False
        self._publish_status(False)

    def _exec_retract(self):
        self._busy = True
        self._publish_status(True)
        for motor_id in range(3):
            self._set_motor_speed(motor_id=motor_id, **SLOW_SPEED)
        self._cycle_count += 1
        self.get_logger().info(f"--- Retract cycle {self._cycle_count} ---")
        self.retract_cycle()
        self._busy = False
        self._publish_status(False)


    def _set_motor_speed(self, motor_id: int, vmax: int, amax: int, dmax: int,
                         vstart: int = 0, vstop: int = 10):
        msg = Float32MultiArray()
        msg.data = [float(motor_id), float(vmax), float(amax), float(dmax),
                    float(vstart), float(vstop)]
        self.speed_pub.publish(msg)
        time.sleep(0.15)

    def _send(self, back_grip_steps: int, bellow_steps: int, front_grip_steps: int):
        msg = Int32MultiArray()
        msg.data = [int(bellow_steps), int(back_grip_steps), int(front_grip_steps)]
        self.pub.publish(msg)

    def _wait(self, back_grip_steps: int, bellow_steps: int, front_grip_steps: int,
              tolerance: int = 5):
        """Block until all three motors reach their targets."""
        while True:
            rclpy.spin_once(self, timeout_sec=0.01)
            if (abs(self.current_positions[self.M_BACK_GRIP]  - back_grip_steps)  <= tolerance and
                    abs(self.current_positions[self.M_BELLOW]     - bellow_steps)     <= tolerance and
                    abs(self.current_positions[self.M_FRONT_GRIP] - front_grip_steps) <= tolerance):
                break
            time.sleep(0.01)

    def _move(self, back_grip_ml: float, bellow_ml: float, front_grip_ml: float,
              label: str = ""):
        """Convert ml volumes to steps, send command, wait for completion."""
        bg = ml_to_steps(back_grip_ml)
        bw = ml_to_steps(bellow_ml)
        fg = ml_to_steps(front_grip_ml)
        if label:
            self.get_logger().info(
                f"[{label}]  back_grip={back_grip_ml}ml  bellow={bellow_ml}ml  front_grip={front_grip_ml}ml"
            )
        self._send(bg, bw, fg)
        self._wait(bg, bw, fg)
        self._cmd_ml = [back_grip_ml, bellow_ml, front_grip_ml]


    def go_to_idle(self):
        """Move all motors to idle position."""
        self._move(self.IDLE_ML, self.IDLE_ML, self.IDLE_ML, label="Idle")

    def run_cycle(self):
        """Execute one full inchworm locomotion cycle."""
        I  = self.IDLE_ML
        G  = self.GRIPPED_ML
        BF = self.BELLOW_FULL_ML
        BD = self.BELLOW_DEFLATED_ML

    
        self._move(I, BF, I, label="Step 1 - Bellow inflate")
        self._move(G, BF, I, label="Step 2 - Back gripper grip")
        self._move(G, BD, I, label="Step 3 - Bellow deflate")
        self._move(G, BD, G, label="Step 4 - Front gripper grip")
        self._move(I, BD, G, label="Step 5 - Back gripper release")
        self._move(I, BF, G, label="Step 6 - Bellow inflate")
        self._move(G, BF, G, label="Step 7 - Back gripper grip")
        self._move(G, BF, I, label="Step 8 - Front gripper release")

        self.get_logger().info("Insert cycle complete.")

    def retract_cycle(self):
        """Execute one full retract (reverse) locomotion cycle."""
        I  = self.IDLE_ML
        G  = self.GRIPPED_ML
        BF = self.BELLOW_FULL_ML
        BD = self.BELLOW_DEFLATED_ML

  
        # Step 1: Front gripper grips only — keep back and bellow at their current commanded position
        bk, bw, _ = self._cmd_ml
        self._move(bk, bw, G, label="Retract 1 - Front gripper grip")
        self._move(I, BD, G, label="Retract 2 - Bellow deflate")
        self._move(G, BD, G, label="Retract 3 - Back gripper grip")
        self._move(G, BD, I, label="Retract 4 - Front gripper release")
        self._move(G, BF, I, label="Retract 5 - Bellow inflate")
        self._move(G, BF, G, label="Retract 6 - Front gripper grip")
        self._move(I, BF, G, label="Retract 7 - Back gripper release")

        self.get_logger().info("Retract cycle complete.")


def main():
    rclpy.init()
    node = RunningNode()

    node.get_logger().info("Motors ready. Send commands via: ros2 topic pub /run_cmd std_msgs/msg/String \"data: 'insert'\"")

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.get_logger().info("Returning to idle.")
    node.go_to_idle()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
