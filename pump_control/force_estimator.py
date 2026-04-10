#!/usr/bin/env python3
"""
  P_total = pressure sensor reading
  P_internal = calculated from bellow volume using P-V polynomial
  P_external = P_total - P_internal
  F_estimated = P_external * a(V)

Topics published (visualise in PlotJuggler):
  /pressure          — raw sensor (already exists)
  /p_internal        — P_internal(V) from P-V model
  /p_external        — ΔP = P_total - P_internal
  /force_estimated   — estimated force [N]
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Int32MultiArray
import numpy as np
from pathlib import Path

# Support both ROS2 package import and direct script execution
try:
    from pump_control.motor_utils import steps_to_ml, get_pkg_src_root
except ModuleNotFoundError:
    from motor_utils import steps_to_ml, get_pkg_src_root

# Format: dF/dP(V) = a*V³ + b*V² + c*V + d  [N/kPa]
TRANSMISSION_COEFFS = np.array([-0.13265874, -0.17025696, -0.08318344, -0.13749321])

class ForceEstimator(Node):

    def __init__(self):
        super().__init__('force_estimator')

        self.pv_coeffs = None
        self.pv_poly = None

        self.current_pressure_total = 0.0
        self.current_bell_volume = 0.0  # ml

        # Subscribers
        self.pressure_sub = self.create_subscription(
            Float32, '/pressure', self.pressure_callback, 10)
        self.motor_pos_sub = self.create_subscription(
            Int32MultiArray, '/motor_pos', self.motor_pos_callback, 10)

        # Publishers
        self.force_pub    = self.create_publisher(Float32, '/force_estimated', 10)
        self.p_int_pub    = self.create_publisher(Float32, '/p_internal',      10)
        self.p_ext_pub    = self.create_publisher(Float32, '/p_external',      10)

        # Load P-V model
        self.load_pv_coefficients()

        # Estimation timer at 100 Hz
        self.create_timer(0.01, self.estimate_force_callback)

        self.get_logger().info("Force Estimator node started.")
        self.get_logger().info("Publishing: /p_internal, /p_external, /force_estimated")
        self.get_logger().info("Open PlotJuggler and subscribe to those topics.")
        self.get_logger().info(f"Transmission coeffs: {TRANSMISSION_COEFFS}")
        
        # Debug timer to log current state every 2 seconds
        self.create_timer(2.0, self.debug_state_callback)

    def pressure_callback(self, msg):
        self.current_pressure_total = msg.data

    def load_pv_coefficients(self):
        coeff_file = get_pkg_src_root() / "characterisation_data" / "pv_model_coeffs.txt"
        if not coeff_file.exists():
            self.get_logger().warn(f"P-V coefficient file not found: {coeff_file}")
            self.get_logger().warn("Run pv_model.py first to generate coefficients!")
            return
        try:
            self.pv_coeffs = np.loadtxt(coeff_file)
            self.pv_poly = np.poly1d(self.pv_coeffs)
            self.get_logger().info(f"✓ Loaded P-V model coefficients: {self.pv_coeffs}")
        except Exception as e:
            self.get_logger().error(f"Failed to load P-V coefficients: {e}")

    def motor_pos_callback(self, msg):
        if len(msg.data) >= 1:
            self.current_bell_volume = steps_to_ml(msg.data[0])

    def debug_state_callback(self):
        """Log current state every 2 seconds for debugging"""
        if self.pv_poly is None:
            self.get_logger().warn("P-V polynomial not loaded! Run pv_model.py first.")
            return
        p_int = float(self.pv_poly(self.current_bell_volume))

    def get_transmission(self, volume: float) -> float:
        return float(np.poly1d(TRANSMISSION_COEFFS)(volume))

    def estimate_force_callback(self):
        if self.pv_poly is None:
            return

        p_int = float(self.pv_poly(self.current_bell_volume))
        p_ext = self.current_pressure_total - p_int
        f_est = p_ext * self.get_transmission(self.current_bell_volume)

        def pub(publisher, value):
            msg = Float32()
            msg.data = float(value)
            publisher.publish(msg)

        pub(self.force_pub,  f_est)
        pub(self.p_int_pub,  p_int)
        pub(self.p_ext_pub,  p_ext)


def main():
    rclpy.init()
    node = ForceEstimator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down force estimator...")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()


