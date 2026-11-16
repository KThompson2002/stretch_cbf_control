"""
Live plot of the velocity-mode gripper: commanded direction, expected motion and
measured motion. Runs anywhere on the ROS graph (e.g. a laptop) and only uses topics,
so it works the same for sim and hardware. Needs cbf_filter in gripper_mode:=velocity.

  input    = direction on dir_topic (+1 open, -1 close, 0 stop), zeroed once older than
             cmd_timeout exactly like ee_velocity's watchdog
  expected = open-loop integral of input * gripper_speed, clamped to the open/closed
             positions (what ee_velocity's jog target does without the max_lead limit),
             re-seeded from actual at each motion onset
  actual   = finger_joint on /joint_states, mapped back to Stretch Body gripper units

Everything is in Stretch Body gripper units, the units of gripper_speed and
gripper_max_lead. The gripper parameters are read from the running ee_velocity node
(ee_velocity_node) so they always match it; this node's own values are the fallback.
On close, writes a CSV and PNG to log_dir.

ros2 run stretch_ee_vel_control gripper_tracking_plot --ros-args -p window_s:=20.0
"""
import csv
import os
import signal
import threading
import time
from collections import deque

import matplotlib.pyplot as plt
import numpy as np
import rclpy
from matplotlib.animation import FuncAnimation
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import Int8

ACTUAL_COLOR = "#2a78d6"
EXPECTED_COLOR = "#eb6834"
INK, MUTED, GRID = "#0b0b0b", "#52514e", "#e4e3df"

# Gripper parameters shared with ee_velocity (fetched from it when it is running)
GRIPPER_PARAMS = {
    "gripper_open_pos": 250.0,
    "gripper_closed_pos": 50.0,
    "gripper_open_rad": 0.4,
    "gripper_closed_rad": 0.0,
    "gripper_speed": 250.0,
    "gripper_max_lead": 50.0,
    "cmd_timeout": 0.25,
}


class GripperTrackingPlot(Node):
    def __init__(self):
        super().__init__("gripper_tracking_plot")
        self.declare_parameter("dir_topic", "/ee_velocity/gripper_dir")
        self.declare_parameter("finger_joint", "joint_gripper_finger_left")
        self.declare_parameter("ee_velocity_node", "/ee_velocity")   # "" skips the fetch
        self.declare_parameter("rate_hz", 30.0)
        self.declare_parameter("vel_window_s", 0.2)   # measured velocity: slope over this span
        self.declare_parameter("reset_on_motion", True)
        self.declare_parameter("window_s", 20.0)
        self.declare_parameter("log_dir", "~/.ros/gripper_tracking")  # "" disables saving
        for name, default in GRIPPER_PARAMS.items():
            self.declare_parameter(name, default)

        p = lambda n: self.get_parameter(n).value
        self.joint = p("finger_joint")
        self.vel_window = p("vel_window_s")
        self.reset_on_motion = p("reset_on_motion")
        self.window = p("window_s")
        self.log_dir = p("log_dir")

        g = {n: float(p(n)) for n in GRIPPER_PARAMS}
        source = self.fetch_params(p("ee_velocity_node"), g)
        self.p_open, self.p_closed = g["gripper_open_pos"], g["gripper_closed_pos"]
        self.r_open, self.r_closed = g["gripper_open_rad"], g["gripper_closed_rad"]
        self.speed, self.max_lead, self.timeout = g["gripper_speed"], g["gripper_max_lead"], g["cmd_timeout"]
        if self.p_open == self.p_closed or self.r_open == self.r_closed:
            raise ValueError("gripper open and closed positions must differ")
        self.lo, self.hi = sorted((self.p_open, self.p_closed))

        self.lock = threading.Lock()
        self.dir = 0
        self.last_dir = -np.inf
        self.actual = None                      # newest measured position [units]
        self.history = deque()                  # (t, position) for the velocity slope
        self.expected = None
        self.was_moving = False
        self.t0 = time.monotonic()
        self.last_tick = None
        # full history for the saved CSV; plot reads a trailing window of it
        self.rows = []

        self.create_subscription(Int8, p("dir_topic"), self.on_dir, 10)
        self.create_subscription(JointState, "/joint_states", self.on_joints, 10)
        self.create_timer(1.0 / p("rate_hz"), self.tick)
        self.get_logger().info(
            f"Tracking {self.joint} against {p('dir_topic')} (params from {source}): "
            f"open {self.p_open:g} / closed {self.p_closed:g} units, speed {self.speed:g} units/s, "
            f"max_lead {self.max_lead:g}, cmd_timeout {self.timeout:g}s")

    def fetch_params(self, node_name, g):
        """Overwrite g with the running ee_velocity's values. Returns where they came from."""
        if not node_name:
            return "this node"
        cli = self.create_client(GetParameters, f"{node_name.rstrip('/')}/get_parameters")
        try:
            if not cli.wait_for_service(timeout_sec=3.0):
                self.get_logger().warn(f"{node_name} not found; using this node's gripper parameters")
                return "this node"
            names = list(GRIPPER_PARAMS)
            fut = cli.call_async(GetParameters.Request(names=names))
            rclpy.spin_until_future_complete(self, fut, timeout_sec=3.0)
            if fut.result() is None:
                self.get_logger().warn(f"No answer from {node_name}; using this node's gripper parameters")
                return "this node"
            for name, v in zip(names, fut.result().values):
                if v.type == ParameterType.PARAMETER_DOUBLE:
                    g[name] = v.double_value
                elif v.type == ParameterType.PARAMETER_INTEGER:
                    g[name] = float(v.integer_value)
            return node_name
        finally:
            self.destroy_client(cli)

    def to_units(self, rad):
        """Finger angle -> Stretch Body gripper units (inverse of ee_velocity's _finger_rad)."""
        return self.p_closed + (rad - self.r_closed) * (self.p_open - self.p_closed) / (self.r_open - self.r_closed)

    def on_dir(self, msg):
        with self.lock:
            self.dir = int(np.sign(msg.data))
            self.last_dir = time.monotonic()

    def on_joints(self, msg):
        if self.joint not in msg.name:
            return
        pos = self.to_units(msg.position[msg.name.index(self.joint)])
        now = time.monotonic()
        with self.lock:
            self.actual = pos
            self.history.append((now, pos))
            while len(self.history) > 2 and now - self.history[1][0] >= self.vel_window:
                self.history.popleft()

    def measured_velocity(self):
        """Slope over the last vel_window_s. The gripper status updates slower than
        /joint_states (repeated values), so a frame-to-frame difference would be spiky."""
        if len(self.history) < 2:
            return 0.0
        (t0, p0), (t1, p1) = self.history[0], self.history[-1]
        return (p1 - p0) / (t1 - t0) if t1 > t0 else 0.0

    def tick(self):
        now = time.monotonic()
        dt = 0.0 if self.last_tick is None else now - self.last_tick
        self.last_tick = now
        with self.lock:
            if self.actual is None:
                return
            actual, vel = self.actual, self.measured_velocity()
            d = self.dir if now - self.last_dir <= self.timeout else 0
        moving = d != 0

        if self.expected is None or (moving and not self.was_moving and self.reset_on_motion):
            self.expected = min(max(actual, self.lo), self.hi)
        before = self.expected
        if moving:
            step = d * self.speed * dt * np.sign(self.p_open - self.p_closed)   # +d is toward open
            self.expected = min(max(self.expected + step, self.lo), self.hi)
        exp_vel = (self.expected - before) / dt if dt > 0 else 0.0
        self.was_moving = moving

        with self.lock:
            self.rows.append((now - self.t0, d, actual, self.expected, vel, exp_vel))

    def snapshot(self):
        with self.lock:
            if not self.rows:
                return None
            a = np.array(self.rows)
        return a[a[:, 0] >= a[-1, 0] - self.window] if self.window > 0 else a

    def save(self, fig):
        if not self.log_dir or not self.rows:
            return
        d = os.path.expanduser(self.log_dir)
        os.makedirs(d, exist_ok=True)
        stem = os.path.join(d, f"gripper_track_{time.strftime('%Y%m%d_%H%M%S')}")
        with self.lock, open(stem + ".csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "dir", "act_pos", "exp_pos", "act_vel", "exp_vel"])
            w.writerows(self.rows)
        # re-render with the full run, not just the live window
        self.window = 0
        draw(self, fig.axes)
        fig.savefig(stem + ".png", dpi=150)
        self.get_logger().info(f"Saved {stem}.csv / .png")


def style(ax, ylabel):
    ax.set_ylabel(ylabel, color=MUTED)
    ax.grid(True, color=GRID, linewidth=0.8)
    ax.tick_params(colors=MUTED, labelsize=8)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(GRID)


def shade_moving(ax, t, moving):
    edges = np.flatnonzero(np.diff(np.r_[0, moving, 0]))
    for start, stop in zip(edges[::2], edges[1::2]):
        ax.axvspan(t[start], t[stop - 1], color=MUTED, alpha=0.08, linewidth=0)


def label_last(ax, t, y, text):
    ax.annotate(text, (t[-1], y[-1]), xytext=(4, 0), textcoords="offset points",
                color=INK, fontsize=8, va="center")


def draw(node, axes):
    a = node.snapshot()
    if a is None:
        return
    t, d = a[:, 0], a[:, 1]
    act, exp, act_vel, exp_vel = a[:, 2], a[:, 3], a[:, 4], a[:, 5]
    moving = d != 0
    err = act - exp
    for ax in axes:
        ax.clear()
        shade_moving(ax, t, moving)

    ax = axes[0]
    ax.step(t, d, where="post", color=EXPECTED_COLOR, lw=2)
    ax.set_yticks([-1, 0, 1], ["close", "stop", "open"])
    ax.set_ylim(-1.4, 1.4)
    style(ax, "input")
    ax.set_title("Velocity-mode gripper (shaded = commanding)", color=INK, fontsize=10, loc="left")

    ax = axes[1]
    for limit, name in ((node.p_open, "open"), (node.p_closed, "closed")):
        ax.axhline(limit, color=MUTED, lw=1, ls=":")
        ax.annotate(name, (t[0], limit), xytext=(2, 2), textcoords="offset points",
                    color=MUTED, fontsize=7)
    ax.plot(t, act, color=ACTUAL_COLOR, lw=2, label="actual")
    ax.plot(t, exp, color=EXPECTED_COLOR, lw=2, ls="--", label="expected")
    label_last(ax, t, act, f"{act[-1]:.0f}")
    ax.legend(loc="upper right", frameon=False, fontsize=8, ncol=2)
    style(ax, "position [units]")

    ax = axes[2]
    ax.axhline(0, color=GRID, lw=1)
    ax.plot(t, act_vel, color=ACTUAL_COLOR, lw=2, label="actual")
    ax.plot(t, exp_vel, color=EXPECTED_COLOR, lw=2, ls="--", label="expected")
    label_last(ax, t, act_vel, f"{act_vel[-1]:.0f} units/s")
    style(ax, "velocity [units/s]")

    ax = axes[3]
    for lead in (node.max_lead, -node.max_lead):
        ax.axhline(lead, color=MUTED, lw=1, ls=":")
    ax.annotate("±max_lead", (t[0], node.max_lead), xytext=(2, 2), textcoords="offset points",
                color=MUTED, fontsize=7)
    ax.axhline(0, color=GRID, lw=1)
    ax.plot(t, err, color=ACTUAL_COLOR, lw=2)
    label_last(ax, t, err, f"{err[-1]:.0f}")
    style(ax, "actual − expected [units]")
    ax.set_xlabel("time [s]", color=MUTED)


def main(args=None):
    # Ctrl-C closes the window instead of rclpy shutting ROS down mid-redraw: save()
    # then runs with ROS still up, and the spin thread stops before ROS shuts down
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = GripperTrackingPlot()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()

    fig, axes = plt.subplots(4, 1, figsize=(10, 9), sharex=True,
                             gridspec_kw={"height_ratios": [0.6, 1.4, 1, 1]})
    axes = list(axes)
    fig.tight_layout()

    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())

    def update(_):
        if stop.is_set():
            plt.close(fig)   # ends plt.show()
            return
        draw(node, axes)

    _anim = FuncAnimation(fig, update, interval=150, cache_frame_data=False)
    try:
        plt.show()
    finally:
        node.save(fig)
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
