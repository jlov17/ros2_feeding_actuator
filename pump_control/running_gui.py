#!/usr/bin/env python3
"""
Running Control GUI: Tkinter interface for commanding the running node.

Publishes to /run_cmd (std_msgs/String): 'idle' | 'insert' | 'retract'
"""
import threading
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import tkinter as tk


class RunningCmdNode(Node):
    def __init__(self):
        super().__init__('running_gui')
        self.pub = self.create_publisher(String, '/run_cmd', 10)
        self.create_subscription(String, '/run_status', self._status_callback, 10)
        self.on_status_change = None  # set by GUI
        self.get_logger().info("Running GUI node started.")

    def send_cmd(self, cmd: str):
        msg = String()
        msg.data = cmd
        self.pub.publish(msg)
        self.get_logger().info(f"Sent command: {cmd}")

    def _status_callback(self, msg: String):
        if self.on_status_change:
            self.on_status_change(msg.data)


class RunningGUI:
    # Colour palette (dark, matches other GUIs)
    BG       = "#1e1e2e"
    FG       = "#cdd6f4"
    BTN_BG   = "#313244"
    BTN_FG   = "#cdd6f4"
    IDLE_COL    = "#89b4fa"   # blue
    INSERT_COL  = "#a6e3a1"   # green
    RETRACT_COL = "#f38ba8"   # red
    ACTIVE_COL  = "#fab387"   # orange — pressed state

    WARN_TEXT    = '⚠  DO NOT connect the robot\n   Press IDLE first'
    CONNECT_TEXT = '✓  Idle complete\n   Now connect the robot'

    def __init__(self, node: RunningCmdNode):
        self.node = node
        self._init_complete   = False   # INSERT/RETRACT locked until first idle done
        self._awaiting_init   = False   # True while waiting for busy→idle after first press

        self.root = tk.Tk()
        self.root.title("Running Control")
        self.root.resizable(False, False)
        self.root.configure(bg=self.BG)

        # ── Title ────────────────────────────────────────────────────────────
        tk.Label(
            self.root, text="Running Control",
            bg=self.BG, fg=self.FG,
            font=("Helvetica", 15, "bold"),
        ).pack(pady=(18, 4), padx=30)

        tk.Frame(self.root, bg="#45475a", height=1).pack(fill=tk.X, padx=20)

        # ── Init instruction banner ───────────────────────────────────────────
        self._banner_var = tk.StringVar(value=self.WARN_TEXT)
        self._banner_frame = tk.Frame(self.root, bg='#45380a', padx=14, pady=10)
        self._banner_frame.pack(fill=tk.X, padx=20, pady=(12, 0))
        self._banner_lbl = tk.Label(
            self._banner_frame,
            textvariable=self._banner_var,
            bg='#45380a', fg='#fab387',
            font=("Helvetica", 11, "bold"),
            justify=tk.LEFT,
        )
        self._banner_lbl.pack(anchor='w')

        # ── Status ───────────────────────────────────────────────────────────
        status_frame = tk.Frame(self.root, bg=self.BG)
        status_frame.pack(pady=(12, 0))

        tk.Label(
            status_frame, text="Last command:",
            bg=self.BG, fg="#6c7086",
            font=("Helvetica", 10),
        ).grid(row=0, column=0, sticky="e", padx=(0, 6))

        self._status_var = tk.StringVar(value="—")
        self._status_lbl = tk.Label(
            status_frame, textvariable=self._status_var,
            bg=self.BG, fg=self.FG,
            font=("Helvetica", 10, "bold"), width=10, anchor="w",
        )
        self._status_lbl.grid(row=0, column=1, sticky="w")

        # ── Buttons ──────────────────────────────────────────────────────────
        btn_frame = tk.Frame(self.root, bg=self.BG)
        btn_frame.pack(pady=20, padx=30)

        btn_cfg = dict(
            font=("Helvetica", 12, "bold"),
            relief=tk.FLAT,
            bd=0,
            padx=18,
            pady=10,
            cursor="hand2",
            width=10,
        )

        self._idle_btn = tk.Button(
            btn_frame,
            text="IDLE",
            bg=self.IDLE_COL, fg=self.BG,
            activebackground=self.ACTIVE_COL,
            command=self._on_idle,
            **btn_cfg,
        )
        self._idle_btn.grid(row=0, column=0, columnspan=2, pady=(0, 10))

        self._insert_btn = tk.Button(
            btn_frame,
            text="INSERT",
            bg=self.INSERT_COL, fg=self.BG,
            activebackground=self.ACTIVE_COL,
            command=self._on_insert,
            **btn_cfg,
        )
        self._insert_btn.grid(row=1, column=0, padx=(0, 8))

        self._retract_btn = tk.Button(
            btn_frame,
            text="RETRACT",
            bg=self.RETRACT_COL, fg=self.BG,
            activebackground=self.ACTIVE_COL,
            command=self._on_retract,
            **btn_cfg,
        )
        self._retract_btn.grid(row=1, column=1, padx=(8, 0))

        # ── Cycle counter ─────────────────────────────────────────────────────
        counter_frame = tk.Frame(self.root, bg=self.BG)
        counter_frame.pack(pady=(0, 18))

        tk.Label(
            counter_frame, text="Cycles sent:",
            bg=self.BG, fg="#6c7086",
            font=("Helvetica", 9),
        ).grid(row=0, column=0, padx=(0, 6))

        self._cycle_count = 0
        self._cycle_var = tk.StringVar(value="0")
        tk.Label(
            counter_frame, textvariable=self._cycle_var,
            bg=self.BG, fg=self.FG,
            font=("Helvetica", 9, "bold"),
        ).grid(row=0, column=1)

        # Start with INSERT/RETRACT locked out
        self._set_buttons_enabled(True)

        # Hook into node status updates
        node.on_status_change = self._on_status_update

    # ── Status / button state ─────────────────────────────────────────────────

    def _on_status_update(self, status: str):
        """Called from the ROS spin thread — schedule on tkinter main thread."""
        self.root.after(0, lambda: self._handle_status(status))

    def _handle_status(self, status: str):
        busy = (status == 'busy')
        if not busy and self._awaiting_init:
            # First idle command has completed — unlock the full UI
            self._awaiting_init  = False
            self._init_complete  = True
            self._banner_frame.config(bg='#1a3a1e')
            self._banner_lbl.config(bg='#1a3a1e', fg='#a6e3a1',
                                    text=self.CONNECT_TEXT)
            self._banner_var.set(self.CONNECT_TEXT)
        self._set_buttons_enabled(not busy)

    def _set_buttons_enabled(self, enabled: bool):
        if enabled:
            self._idle_btn.config(state=tk.NORMAL, bg=self.IDLE_COL, fg=self.BG)
            # INSERT / RETRACT stay locked until init idle is done
            if self._init_complete:
                self._insert_btn.config(state=tk.NORMAL, bg=self.INSERT_COL, fg=self.BG)
                self._retract_btn.config(state=tk.NORMAL, bg=self.RETRACT_COL, fg=self.BG)
            else:
                self._insert_btn.config(state=tk.DISABLED, bg="#45475a", fg="#6c7086")
                self._retract_btn.config(state=tk.DISABLED, bg="#45475a", fg="#6c7086")
        else:
            self._idle_btn.config(state=tk.DISABLED, bg="#45475a", fg="#6c7086")
            self._insert_btn.config(state=tk.DISABLED, bg="#45475a", fg="#6c7086")
            self._retract_btn.config(state=tk.DISABLED, bg="#45475a", fg="#6c7086")

    # ── Button callbacks ──────────────────────────────────────────────────────

    def _on_idle(self):
        if not self._init_complete:
            self._awaiting_init = True
        self._set_buttons_enabled(False)
        self.node.send_cmd('idle')
        self._status_var.set('idle')
        self._status_lbl.config(fg=self.IDLE_COL)

    def _on_insert(self):
        self._set_buttons_enabled(False)
        self.node.send_cmd('insert')
        self._cycle_count += 1
        self._cycle_var.set(str(self._cycle_count))
        self._status_var.set('insert')
        self._status_lbl.config(fg=self.INSERT_COL)

    def _on_retract(self):
        self._set_buttons_enabled(False)
        self.node.send_cmd('retract')
        self._cycle_count += 1
        self._cycle_var.set(str(self._cycle_count))
        self._status_var.set('retract')
        self._status_lbl.config(fg=self.RETRACT_COL)

    def run(self):
        self.root.mainloop()


def main():
    rclpy.init()
    node = RunningCmdNode()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    try:
        gui = RunningGUI(node)
        gui.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        spin_thread.join(timeout=2.0)


if __name__ == '__main__':
    main()
