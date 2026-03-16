#!/usr/bin/env python3
"""
Motor Monitor GUI: Live visualization of motor positions as vertical sliders.

Subscribes to /motor_pos and shows bell, gripper, and translation positions
updating in real time. Runs as a standalone ROS2 node in the background.
"""
import threading
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray
import tkinter as tk

try:
    from pump_control.motor_utils import ml_to_steps, steps_to_ml, mm_to_steps, steps_to_mm
except ModuleNotFoundError:
    from motor_utils import ml_to_steps, steps_to_ml, mm_to_steps, steps_to_mm

# ── Physical ranges ──────────────────────────────────────────────────────────
MAX_BELL_ML      = 1.0
MAX_GRIPPER_ML   = 1.0
MAX_X_MM         = 15.0

MAX_BELL_STEPS    = ml_to_steps(MAX_BELL_ML)
MAX_GRIPPER_STEPS = ml_to_steps(MAX_GRIPPER_ML)
MAX_X_STEPS       = mm_to_steps(MAX_X_MM)

MOTORS = [
    {"name": "M1", "unit": "ml",  "max_steps": MAX_BELL_STEPS,    "to_unit": steps_to_ml,  "fmt": ".3f"},
    {"name": "M2", "unit": "ml",  "max_steps": MAX_GRIPPER_STEPS,  "to_unit": steps_to_ml,  "fmt": ".3f"},
    {"name": "M3", "unit": "mm",  "max_steps": MAX_X_STEPS,        "to_unit": steps_to_mm,  "fmt": ".2f"},
]

UPDATE_MS = 50  # GUI refresh interval


class MotorMonitorNode(Node):
    def __init__(self):
        super().__init__('motor_monitor')
        self.positions = [0, 0, 0]
        self.create_subscription(
            Int32MultiArray, '/motor_pos', self._pos_callback, 10)
        self.get_logger().info("Motor Monitor node started — watching /motor_pos")

    def _pos_callback(self, msg):
        self.positions = list(msg.data[:3])


class MonitorGUI:
    def __init__(self, node: MotorMonitorNode):
        self.node = node
        self.root = tk.Tk()
        self.root.title("Motor Monitor")
        self.root.resizable(False, False)

        # Dark background
        BG   = "#1e1e2e"
        FG   = "#cdd6f4"
        TRACK = "#313244"
        FILL  = "#89b4fa"

        self.root.configure(bg=BG)

        self._bars   = []
        self._labels = []

        frame = tk.Frame(self.root, bg=BG, padx=20, pady=16)
        frame.pack()

        for i, m in enumerate(MOTORS):
            col_frame = tk.Frame(frame, bg=BG, padx=12)
            col_frame.grid(row=0, column=i)

            # Motor name
            tk.Label(col_frame, text=m["name"], bg=BG, fg=FG,
                     font=("Helvetica", 11, "bold")).pack(pady=(0, 6))

            # Canvas for the vertical bar
            canvas = tk.Canvas(col_frame, width=60, height=260,
                               bg=TRACK, highlightthickness=0)
            canvas.pack()

            # Background track
            canvas.create_rectangle(20, 5, 40, 255, fill=BG, outline="")

            # Fill bar (grows upward from bottom)
            bar = canvas.create_rectangle(20, 255, 40, 255, fill=FILL, outline="")

            # Max label (steps)
            tk.Label(col_frame, text=f"{m['max_steps']} steps",
                     bg=BG, fg=FG, font=("Helvetica", 8)).pack()

            # Steps value label
            step_lbl = tk.Label(col_frame, text="0 steps", bg=BG, fg=FILL,
                                font=("Helvetica", 10, "bold"))
            step_lbl.pack(pady=(2, 0))

            self._bars.append((canvas, bar))
            self._labels.append(step_lbl)

        self._schedule_update()

    def _schedule_update(self):
        self._update()
        self.root.after(UPDATE_MS, self._schedule_update)

    def _update(self):
        positions = self.node.positions
        for i, m in enumerate(MOTORS):
            steps = positions[i] if i < len(positions) else 0
            steps = max(0, min(steps, m["max_steps"]))

            fraction = steps / m["max_steps"] if m["max_steps"] > 0 else 0

            canvas, bar = self._bars[i]
            # Bar grows upward: top_y decreases as fraction increases
            top_y = 255 - int(fraction * 250)
            canvas.coords(bar, 20, top_y, 40, 255)

            step_lbl = self._labels[i]
            step_lbl.config(text=f"{steps} steps")

    def run(self):
        self.root.mainloop()


def main():
    rclpy.init()
    node = MotorMonitorNode()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    try:
        gui = MonitorGUI(node)
        gui.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        spin_thread.join(timeout=2.0)


if __name__ == '__main__':
    main()
