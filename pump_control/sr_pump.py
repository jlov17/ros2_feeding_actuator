import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from adi_tmcl.srv import TmcCustomCmd

# Axis Parameter numbers
AP_ACTUAL_SPEED     = 3
AP_MAX_SPEED        = 4
AP_MAX_ACCEL        = 5
AP_MAX_CURRENT      = 6
AP_STANDBY_CURRENT  = 7
AP_LEFT_SW_POLARITY = 25   # 0 = normal (NO switch)
AP_POWER_DOWN_DELAY = 214
AP_MICROSTEP_RES    = 140
AP_REF_SEARCH_MODE  = 193
AP_REF_SEARCH_SPEED = 194
AP_REF_SWITCH_SPEED = 195

RFS_START  = 0
RFS_STOP   = 1
RFS_STATUS = 2

NUM_MOTORS = 6

# Motor configuration — identical for all axes
MICROSTEP_AP_VALUE     = 8
MOTOR_MAX_CURRENT      = 40
MOTOR_STANDBY_CURRENT  = 8
MOTOR_POWER_DOWN_DELAY = 300

REF_SEARCH_MODE  = 1       # Mode 1: search left stop switch only
REF_SEARCH_SPEED = 400000  # pps — fast approach to switch
REF_SWITCH_SPEED = 5000    # pps — slow calibration creep (finds centre of switch)
REF_MAX_SPEED    = 400000  # pps — AP 4 cap during homing; must be >= REF_SEARCH_SPEED
REF_ACCEL        = 1000000 # pps/s² — ramp-up during homing
MOTOR_SPEED      = 45000   # pps — AP 4 restored after homing
MOTOR_ACCEL      = 10000   # pps/s² — AP 5 restored after homing
STATUS_POLL_HZ   = 10      # how often to poll RFS STATUS per motor


class MultiHomingNode(Node):
    def __init__(self):
        super().__init__('sr_pump')

        self.cb_group = ReentrantCallbackGroup()

        self.tmcl_client = self.create_client(
            TmcCustomCmd, '/tmcm1/tmcl_custom_cmd',
            callback_group=self.cb_group,
        )

        self._startup_done = False
        self._executor     = None
        self._poll_timer   = None
        self._homed        = [False] * NUM_MOTORS
        self._vel_logged   = [False] * NUM_MOTORS  # log actual speed once per motor

        self._startup_timer = self.create_timer(
            0.5, self._startup, callback_group=self.cb_group)

        self.get_logger().info(
            f'Multi-pump homing node: RFS mode {REF_SEARCH_MODE} on {NUM_MOTORS} motors.'
        )


    def _startup(self):
        if self._startup_done:
            return
        if not self.tmcl_client.service_is_ready():
            self.get_logger().info('Waiting for /tmcm1/tmcl_custom_cmd ...')
            return

        self._startup_done = True
        self._startup_timer.cancel()

        self.get_logger().info('Service ready — configuring all motors...')

        for motor in range(NUM_MOTORS):
            self._sap(AP_MICROSTEP_RES,    motor, MICROSTEP_AP_VALUE)
            self._sap(AP_MAX_CURRENT,      motor, MOTOR_MAX_CURRENT)
            self._sap(AP_STANDBY_CURRENT,  motor, MOTOR_STANDBY_CURRENT)
            self._sap(AP_POWER_DOWN_DELAY, motor, MOTOR_POWER_DOWN_DELAY)
            self._sap(AP_MAX_SPEED,        motor, REF_MAX_SPEED)
            self._sap(AP_MAX_ACCEL,        motor, REF_ACCEL)
            self._sap(AP_LEFT_SW_POLARITY, motor, 0)
            self._sap(AP_REF_SEARCH_MODE,  motor, REF_SEARCH_MODE)
            self._sap(AP_REF_SEARCH_SPEED, motor, REF_SEARCH_SPEED)
            self._sap(AP_REF_SWITCH_SPEED, motor, REF_SWITCH_SPEED)
            self.get_logger().info(
                f'Motor {motor} AP readback — '
                f'MaxSpeed(4)={self._gap(AP_MAX_SPEED, motor)} '
                f'MaxAccel(5)={self._gap(AP_MAX_ACCEL, motor)} '
                f'RefSearchSpeed(194)={self._gap(AP_REF_SEARCH_SPEED, motor)} '
                f'RefSwitchSpeed(195)={self._gap(AP_REF_SWITCH_SPEED, motor)}'
            )

        self.get_logger().info('Launching RFS on all motors simultaneously...')
        for motor in range(NUM_MOTORS):
            self._rfs(RFS_START, motor)

        self.get_logger().info(
            f'RFS START sent to all {NUM_MOTORS} motors — '
            f'fast approach at {REF_SEARCH_SPEED} pps, '
            f'calibration at {REF_SWITCH_SPEED} pps.'
        )

        self._poll_timer = self.create_timer(
            1.0 / STATUS_POLL_HZ, self._poll_status,
            callback_group=self.cb_group)


    def _poll_status(self):
        all_done = True
        for motor in range(NUM_MOTORS):
            if self._homed[motor]:
                continue
            status = self._rfs(RFS_STATUS, motor)
            if status is None:
                all_done = False
                continue
            # Log actual velocity once per motor while it is moving
            if not self._vel_logged[motor]:
                actual_vel = self._gap(AP_ACTUAL_SPEED, motor)
                self.get_logger().info(
                    f'Motor {motor} actual velocity (AP3) = {actual_vel} pps '
                    f'(commanded AP194 = {REF_SEARCH_SPEED})'
                )
                self._vel_logged[motor] = True
            if status == 0:
                self._homed[motor] = True
                self._sap(AP_MAX_SPEED, motor, MOTOR_SPEED)
                self._sap(AP_MAX_ACCEL, motor, MOTOR_ACCEL)
                self.get_logger().info(
                    f'Motor {motor} homing complete — '
                    f'speed restored to {MOTOR_SPEED} pps, accel to {MOTOR_ACCEL} pps/s².'
                )
            else:
                all_done = False

        if all_done:
            self._poll_timer.cancel()
            self.get_logger().info(
                f'All {NUM_MOTORS} motors homed. System ready.'
            )


    def _rfs(self, instruction_type: int, motor: int):
        req = TmcCustomCmd.Request()
        req.instruction      = 'RFS'
        req.instruction_type = instruction_type
        req.motor_num        = motor
        req.value            = 0
        future = self.tmcl_client.call_async(req)
        self._executor.spin_until_future_complete(future, timeout_sec=0.5)
        if future.done() and future.result() is not None and future.result().result:
            return future.result().output
        return None


    def _gap(self, ap: int, motor: int):
        req = TmcCustomCmd.Request()
        req.instruction      = 'GAP'
        req.instruction_type = ap
        req.motor_num        = motor
        req.value            = 0
        future = self.tmcl_client.call_async(req)
        self._executor.spin_until_future_complete(future, timeout_sec=0.5)
        if future.done() and future.result() is not None and future.result().result:
            return future.result().output
        return None

    def _sap(self, ap: int, motor: int, value: int):
        req = TmcCustomCmd.Request()
        req.instruction      = 'SAP'
        req.instruction_type = ap
        req.motor_num        = motor
        req.value            = value
        future = self.tmcl_client.call_async(req)
        self._executor.spin_until_future_complete(future, timeout_sec=0.5)


def main(args=None):
    rclpy.init(args=args)
    node = MultiHomingNode()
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
