#!/usr/bin/env python3
"""
SR Motor Monitor GUI: Live visualisation of all 6 SR pump positions.

Subscribes to /tmc_info_0 … /tmc_info_5 and shows microstep positions
as vertical bars updating in real time.

Manual Override mode adds per-motor sliders; releasing a slider sends an
absolute position command to the corresponding /cmd_abspos_N topic.
"""
import threading
import rclpy
from rclpy.node import Node
from adi_tmcl.msg import TmcInfo
from std_msgs.msg import Int32
import tkinter as tk

# Motor geometry (matches tmcm6214_motor_sinusoidal.py)
STEPS_PER_REV       = 200
MICROSTEPS_PER_STEP = 256
MM_PER_REV          = 2.0
MAX_STROKE_MM       = 38.1
MICROSTEPS_PER_MM   = (STEPS_PER_REV * MICROSTEPS_PER_STEP) / MM_PER_REV  # 25600
DEG_TO_STEPS        = (STEPS_PER_REV * MICROSTEPS_PER_STEP) / 360.0       # 142.22…
MAX_STEPS           = int(MAX_STROKE_MM * MICROSTEPS_PER_MM)               # 975360

NUM_MOTORS = 6
UPDATE_MS  = 50


class SRGuiNode(Node):
    def __init__(self):
        super().__init__('sr_gui')
        self.positions_steps = [0] * NUM_MOTORS

        for i in range(NUM_MOTORS):
            self.create_subscription(
                TmcInfo, f'/tmc_info_{i}',
                lambda msg, idx=i: self._cb(msg, idx),
                10,
            )

        self._abspos_pubs = [
            self.create_publisher(Int32, f'/cmd_abspos_{i}', 10)
            for i in range(NUM_MOTORS)
        ]

        self.get_logger().info('SR GUI node started — watching /tmc_info_0 … /tmc_info_5')

    def _cb(self, msg: TmcInfo, idx: int):
        # position field is in degrees; convert to microsteps (abs: inflation is negative)
        self.positions_steps[idx] = abs(int(msg.position * DEG_TO_STEPS))

    def send_abspos(self, motor: int, steps: int):
        """Publish an absolute position command (steps → degrees, negative direction)."""
        msg = Int32()
        msg.data = -int(steps / DEG_TO_STEPS)
        self._abspos_pubs[motor].publish(msg)
        self.get_logger().info(f'Manual override: motor {motor} → {steps} steps ({msg.data}°)')


class SRGUI:
    BG    = '#1e1e2e'
    FG    = '#cdd6f4'
    TRACK = '#313244'
    FILL  = '#a6e3a1'
    WARN  = '#f38ba8'   # red highlight for override mode
    MUTED = '#6c7086'

    def __init__(self, node: SRGuiNode):
        self.node     = node
        self._override = False

        self.root = tk.Tk()
        self.root.title('SR Motor Monitor')
        self.root.resizable(False, False)
        self.root.configure(bg=self.BG)

        self._bars    = []
        self._labels  = []
        self._sliders = []   # tk.Scale widgets, hidden until override active
        self._slider_vars = []

        # ── motor columns ──────────────────────────────────────────────────
        motor_frame = tk.Frame(self.root, bg=self.BG, padx=20, pady=16)
        motor_frame.pack()

        for i in range(NUM_MOTORS):
            col = tk.Frame(motor_frame, bg=self.BG, padx=12)
            col.grid(row=0, column=i)

            tk.Label(col, text=f'M{i}', bg=self.BG, fg=self.FG,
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

            # Vertical slider — hidden initially
            var = tk.IntVar(value=0)
            slider = tk.Scale(
                col,
                variable=var,
                from_=int(round(MAX_STEPS / 1000) * 1000), to=0,  # rounded to resolution; top = max, bottom = 0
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
            # Publish only on button release to avoid flooding
            slider.bind('<ButtonRelease-1>',
                        lambda e, idx=i, v=var: self._on_slider_release(idx, v))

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

    # ── override toggle ────────────────────────────────────────────────────
    def _toggle_override(self):
        self._override = not self._override
        if self._override:
            self._override_btn.config(
                text='Manual Override: ON  (click to disable)',
                bg=self.WARN, fg=self.BG)
            # Initialise sliders to current motor positions
            for i, var in enumerate(self._slider_vars):
                var.set(self.node.positions_steps[i])
            for slider in self._sliders:
                slider.pack(pady=(4, 0))
        else:
            self._override_btn.config(
                text='Manual Override: OFF',
                bg=self.TRACK, fg=self.FG)
            for slider in self._sliders:
                slider.pack_forget()

    def _on_slider_release(self, motor: int, var: tk.IntVar):
        if self._override:
            self.node.send_abspos(motor, var.get())

    # ── live position update ───────────────────────────────────────────────
    def _schedule_update(self):
        self._update()
        self.root.after(UPDATE_MS, self._schedule_update)

    def _update(self):
        for i in range(NUM_MOTORS):
            steps = max(0, min(self.node.positions_steps[i], MAX_STEPS))
            fraction = steps / MAX_STEPS

            canvas, bar = self._bars[i]
            top_y = 255 - int(fraction * 250)
            canvas.coords(bar, 20, top_y, 40, 255)
            self._labels[i].config(text=f'{steps} steps')

    def run(self):
        self.root.mainloop()


def main():
    rclpy.init()
    node = SRGuiNode()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    try:
        gui = SRGUI(node)
        gui.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        spin_thread.join(timeout=2.0)


if __name__ == '__main__':
    main()
