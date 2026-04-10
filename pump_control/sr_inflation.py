#!/usr/bin/env python3
import threading

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup

from adi_tmcl.srv import TmcCustomCmd
from adi_tmcl.msg import TmcInfo
from std_msgs.msg import Int32
from pump_control.motor_utils import ml_to_steps
from pump_control.motor_config import STEPS_PER_REV, MICROSTEPS_PER_STEP
from pump_control.sr_motor_config import SYRINGE_DIAMETER_MM


NUM_MOTORS        = 6
INFLATION_VOLUME_ML = 0.33      
MOTOR_SPEED       = 45000          # pps
MOTOR_ACCEL       = 10000          # pps/s²
AP_MAX_SPEED      = 4
AP_MAX_ACCEL      = 5



class SRInflationNode(Node):
    def __init__(self):
        super().__init__('sr_inflation')

        self._cb_group = ReentrantCallbackGroup()
        self._executor = None   # set by main() after adding node

        self._client = self.create_client(
            TmcCustomCmd, '/tmcm1/tmcl_custom_cmd',
            callback_group=self._cb_group,
        )

        self._abspos_pubs = [
            self.create_publisher(Int32, f'/cmd_abspos_{i}', 10)
            for i in range(NUM_MOTORS)
        ]

        self._motor_reached = [False] * NUM_MOTORS
        self._monitoring    = False
        for i in range(NUM_MOTORS):
            self.create_subscription(
                TmcInfo, f'/tmc_info_{i}',
                lambda msg, idx=i: self._tmc_info_cb(msg, idx),
                10,
            )

        self._target_steps = ml_to_steps(INFLATION_VOLUME_ML, syringe_diameter_mm=SYRINGE_DIAMETER_MM)
        # cmd_abspos expects degrees; driver converts to microsteps internally
        # deg = microsteps × 360 / (steps_per_rev × microsteps_per_step)
        # Negative: forward (inflating) direction after homing at left switch
        self._target_deg = -int(self._target_steps * 360.0 / (STEPS_PER_REV * MICROSTEPS_PER_STEP))
        self.get_logger().info(
            f'Inflation volume : {INFLATION_VOLUME_ML} ml  '
            f'→  {self._target_steps} microsteps  ({self._target_deg}°)'
        )

        self.declare_parameter('auto_inflate', False)
        self._auto_inflate = self.get_parameter('auto_inflate').get_parameter_value().bool_value

        # Wait for service in background so spin() can start first
        self._prompt_thread = threading.Thread(
            target=self._wait_then_prompt, daemon=True)
        self._prompt_thread.start()


    def _tmcl(self, instruction: str, itype: int, motor: int, value: int):
        """Send a TMCL command and return the output value, or None on failure."""
        req = TmcCustomCmd.Request()
        req.instruction      = instruction
        req.instruction_type = itype
        req.motor_num        = motor
        req.value            = value
        future = self._client.call_async(req)
        self._executor.spin_until_future_complete(future, timeout_sec=2.0)
        if future.done() and future.result() is not None and future.result().result:
            return future.result().output
        self.get_logger().error(
            f'TMCL {instruction} motor {motor} failed (itype={itype} val={value})')
        return None

    def _wait_then_prompt(self):
        """Block until the service is available, then inflate or prompt."""
        self.get_logger().info('Waiting for /tmcm1/tmcl_custom_cmd …')
        while not self._client.wait_for_service(timeout_sec=1.0):
            if not rclpy.ok():
                return
        self.get_logger().info('Service ready.')
        if self._auto_inflate:
            self._inflate()
        else:
            self._prompt()

    def _prompt(self):
        try:
            answer = input(f'Inflate robot to stabilise ({INFLATION_VOLUME_ML}ml) y/n? ').strip().lower()
        except EOFError:
            answer = ''

        if answer in ('y', 'yes'):
            self._inflate()
        else:
            self.get_logger().info('Inflation cancelled by operator.')

    def _inflate(self):
        """Set speed/accel then send MVP absolute to all motors."""
        self.get_logger().info(
            f'Inflating all {NUM_MOTORS} motors to '
            f'{INFLATION_VOLUME_ML} ml ({self._target_steps} microsteps) …'
        )

        # Configure speed on every motor first
        for motor in range(NUM_MOTORS):
            self._tmcl('SAP', AP_MAX_SPEED, motor, MOTOR_SPEED)
            self._tmcl('SAP', AP_MAX_ACCEL, motor, MOTOR_ACCEL)

        # Send absolute move commands simultaneously via topic (degrees)
        msg = Int32()
        msg.data = self._target_deg
        for motor in range(NUM_MOTORS):
            self._abspos_pubs[motor].publish(msg)

        self.get_logger().info('Inflation commands sent — waiting for motors to reach position…')
        self._motor_reached = [False] * NUM_MOTORS
        self._monitoring    = True

    def _tmc_info_cb(self, msg: TmcInfo, motor_idx: int):
        if not self._monitoring or self._motor_reached[motor_idx]:
            return
        if abs(msg.position - self._target_deg) <= 2:
            self._motor_reached[motor_idx] = True
            if all(self._motor_reached):
                self._monitoring = False
                self.get_logger().info(
                    f'All {NUM_MOTORS} motors inflated to '
                    f'{INFLATION_VOLUME_ML} ml ({self._target_steps} microsteps). '
                    f'Inflation complete.'
                )
                rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = SRInflationNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    node._executor = executor
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
