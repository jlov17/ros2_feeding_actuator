#!/usr/bin/env python3
"""
SFA Motor Monitor GUI: Live visualisation of SFA pump motor positions.

Subscribes to /motor_pos and shows bellow, back gripper and front gripper
positions as vertical bars updating in real time.

Manual Override mode adds per-motor sliders; releasing a slider sends an
absolute position command to /motor_cmd.
"""
import threading
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray
import tkinter as tk

try:
    from pump_control.motor_config import MAX_STEPS
except ModuleNotFoundError:
    from motor_config import MAX_STEPS

MOTORS = [
    {'name': 'Bellow',     'idx': 0},
    {'name': 'Back Grip',  'idx': 1},
    {'name': 'Front Grip', 'idx': 2},
]

NUM_MOTORS = len(MOTORS)
UPDATE_MS  = 50


class SFAGuiNode(Node):
    def __init__(self):
        super().__init__('sfa_gui')
        self.positions = [0] * NUM_MOTORS
        self.create_subscription(
            Int32MultiArray, '/motor_pos', self._pos_callback, 10)
        self._cmd_pub = self.create_publisher(Int32MultiArray, '/motor_cmd', 10)
        self.get_logger().info('Motor Monitor node started — watching /motor_pos')

    def _pos_callback(self, msg):
        self.positions = list(msg.data[:NUM_MOTORS])

    def send_cmd(self, positions: list):
        msg = Int32MultiArray()
        msg.data = [int(p) for p in positions]
        self._cmd_pub.publish(msg)
        vals = ', '.join(f'm{i}={p}' for i, p in enumerate(positions))
        self.get_logger().info(f'Manual override: {vals}')


class SFAGUI:
    BG    = '#1e1e2e'
    FG    = '#cdd6f4'
    TRACK = '#313244'
    FILL  = '#89b4fa'   # blue — matches original sfa_gui
    WARN  = '#f38ba8'   # red for override mode
    MUTED = '#6c7086'

    def __init__(self, node: SFAGuiNode):
        self.node      = node
        self._override = False

        self.root = tk.Tk()
        self.root.title('SFA Motor Monitor')
        self.root.resizable(False, False)
        self.root.configure(bg=self.BG)

        self._bars        = []
        self._labels      = []
        self._sliders     = []
        self._slider_vars = []

        # ── motor columns ──────────────────────────────────────────────────
        motor_frame = tk.Frame(self.root, bg=self.BG, padx=20, pady=16)
        motor_frame.pack()

        for m in MOTORS:
            col = tk.Frame(motor_frame, bg=self.BG, padx=12)
            col.grid(row=0, column=m['idx'])

            tk.Label(col, text=m['name'], bg=self.BG, fg=self.FG,
                     font=('Helvetica', 11, 'bold')).pack(pady=(0, 6))

            canvas = tk.Canvas(col, width=60, height=260,
                               bg=self.TRACK, highlightthickness=0)
            canvas.pack()
            canvas.create_rectangle(20, 5, 40, 255, fill=self.BG, outline='')
            bar = canvas.create_rectangle(20, 255, 40, 255,
                                          fill=self.FILL, outline='')

            tk.Label(col, text=f'{MAX_STEPS} steps',
                     bg=self.BG, fg=self.MUTED,
                     font=('Helvetica', 8)).pack()

            lbl = tk.Label(col, text='0 steps', bg=self.BG, fg=self.FILL,
                           font=('Helvetica', 10, 'bold'))
            lbl.pack(pady=(2, 0))

            var = tk.IntVar(value=0)
            slider = tk.Scale(
                col,
                variable=var,
                from_=int(round(MAX_STEPS / 1000) * 1000), to=0,
                orient=tk.VERTICAL,
                length=260,
                width=18,
                sliderlength=20,
                bg=self.TRACK,
                fg=self.FG,
                troughcolor=self.BG,
                highlightthickness=0,
                showvalue=False,
                resolution=1000,
            )
            slider.bind('<ButtonRelease-1>',
                        lambda e, idx=m['idx'], v=var: self._on_slider_release(idx, v))

            self._bars.append((canvas, bar))
            self._labels.append(lbl)
            self._sliders.append(slider)
            self._slider_vars.append(var)

        # ── override button ────────────────────────────────────────────────
        btn_frame = tk.Frame(self.root, bg=self.BG, pady=10)
        btn_frame.pack()

        self._override_btn = tk.Button(
            btn_frame,
            text='Manual Override: OFF',
            command=self._toggle_override,
            bg=self.TRACK,
            fg=self.FG,
            activebackground=self.WARN,
            activeforeground=self.BG,
            font=('Helvetica', 11, 'bold'),
            relief=tk.FLAT,
            padx=16, pady=6,
        )
        self._override_btn.pack()

        self._schedule_update()

    def _toggle_override(self):
        self._override = not self._override
        if self._override:
            self._override_btn.config(
                text='Manual Override: ON  (click to disable)',
                bg=self.WARN, fg=self.BG)
            for i, var in enumerate(self._slider_vars):
                var.set(self.node.positions[i])
            for slider in self._sliders:
                slider.pack(pady=(4, 0))
        else:
            self._override_btn.config(
                text='Manual Override: OFF',
                bg=self.TRACK, fg=self.FG)
            for slider in self._sliders:
                slider.pack_forget()

    def _on_slider_release(self, motor: int, var: tk.IntVar):
        if not self._override:
            return
        # Build full position array: use slider value for moved motor,
        # current position for all others
        positions = list(self.node.positions)
        positions[motor] = var.get()
        self.node.send_cmd(positions)

    def _schedule_update(self):
        self._update()
        self.root.after(UPDATE_MS, self._schedule_update)

    def _update(self):
        for i in range(NUM_MOTORS):
            steps = max(0, min(self.node.positions[i], MAX_STEPS))
            fraction = steps / MAX_STEPS if MAX_STEPS > 0 else 0

            canvas, bar = self._bars[i]
            top_y = 255 - int(fraction * 250)
            canvas.coords(bar, 20, top_y, 40, 255)
            self._labels[i].config(text=f'{steps} steps')

    def run(self):
        self.root.mainloop()


def main():
    rclpy.init()
    node = SFAGuiNode()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    try:
        gui = SFAGUI(node)
        gui.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        spin_thread.join(timeout=2.0)


if __name__ == '__main__':
    main()
