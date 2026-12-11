#!/usr/bin/env python3
"""
CBF safety filter for Stretch EE velocity control.

  RelativeMove (input_topic) -> filter -> TwistStamped (output_topic, consumed by ee_velocity)

The EE is constrained to a box (or a plane/line through it) in reference_frame:
  plane:=x / y / z -> 1D: moves along one axis between its bounds, the other two held
                      at the latched line
  plane:=xy  -> moves in x/y inside a box, z held at the latched plane
  plane:=yz  -> moves in y/z inside a box, x held at the latched plane
  plane:=xyz -> moves in x/y/z inside a 3D box, nothing held
Free-axis velocities are clamped by a box CBF; commands on held axes are dropped and
replaced by a PI correction that holds the EE on the latched plane/line (enable_plane_hold).
For xyz with ee_velocity's use_base_rotation:=false, x is the base driving, y the arm and
z the lift. Use reference_frame:=odom there: base motion doesn't move the EE in base_link.
dtheta is passed through as angular velocity about the reference z axis.

gripper is not filtered. gripper_mode picks what RelativeMove.gripper means:
  latch    (default): OPEN/CLOSED is forwarded to gripper_topic (std_msgs/Bool,
           true = closed) only when it changes the commanded state; HOLD leaves the gripper alone.
  velocity: OPEN/CLOSED/HOLD mean opening/closing/stop. Every message is forwarded to
           gripper_dir_topic (std_msgs/Int8, +1/-1/0) so ee_velocity's watchdog stops the
           gripper when commands stop; ee_velocity moves it at a fixed speed between the
           open and closed limits.

~/home (std_srvs/Trigger) drives the EE to the home corner of the box (home_<axis> picks
min/max/center per in-plane axis, pulled home_margin inside since the CBF never quite
reaches an edge, or random: a fresh uniform draw between the margin-inset bounds on every
call, e.g. home_y:=max home_z:=random) and returns once it arrives or times out. While homing, incoming
RelativeMove commands are dropped, so homing takes priority.
"""
import threading
import time
import logging

import numpy as np
import rclpy
import rclpy.time
from geometry_msgs.msg import Point, TwistStamped
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool, Int8
from std_srvs.srv import Trigger
from stretch_ee_vel_ctrl_interfaces.msg import RelativeMove
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

AXES = 'xyz'


def _clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


def _quat_to_rot(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class CBFFilter(Node):

    def __init__(self):
        super().__init__('cbf_filter')

        # Axes the EE may move along: 'x', 'y', 'z', 'xy', 'yz' or 'xyz' (axes of reference_frame)
        self.declare_parameter('plane', 'yz')

        # Workspace box bounds in reference_frame [metres]. Only the free axes are
        # used. In base_link the arm extends along -y and the lift is +z; odom matches
        # base_link wherever the base started.
        self.declare_parameter('x_min', -0.3)
        self.declare_parameter('x_max', 0.1)
        # self.declare_parameter('y_min', -0.9)
        self.declare_parameter('y_min', -0.75)
        self.declare_parameter('y_max', -0.4)
        self.declare_parameter('z_min', 0.8)
        # self.declare_parameter('z_max', 1.05)
        self.declare_parameter('z_max', 1.1)

        # CBF decay rate α: higher values brake harder near boundaries
        self.declare_parameter('cbf_alpha', 1.1)

        # Frames. Positions and RelativeMove velocities are in reference_frame; the
        # output twist is rotated into base_link, the frame ee_velocity accepts.
        self.declare_parameter('ee_frame', 'link_grasp_center')
        self.declare_parameter('reference_frame', 'base_link')

        # Topics
        self.declare_parameter('input_topic', '/velocity_pub/vel_command')
        self.declare_parameter('output_topic', '/ee_velocity/ee_cmd_vel')
        self.declare_parameter('gripper_topic', '/ee_velocity/gripper_cmd')
        self.declare_parameter('gripper_mode', 'latch')   # latch | velocity (see module doc)
        self.declare_parameter('gripper_dir_topic', '/ee_velocity/gripper_dir')
        self.declare_parameter('enable_plane_hold', True)
        self.declare_parameter('hold_kp', 2.0)
        self.declare_parameter('hold_ki', 0.1)
        self.declare_parameter('hold_integral_clamp', 0.05)
        self.declare_parameter('hold_correction_max', 0.05)
        self.declare_parameter('hold_relatch_s', 0.5)

        # Homing
        #   home_x/y/z:     'min', 'max', 'center' or 'random' (uniform in the
        #                   margin-inset bounds, redrawn each call) (free axes only)
        #   home_seed:      seed for 'random' homing; -1 seeds from the OS
        #   home_margin:    m, how far inside the box edge the home target sits
        #   home_kp:        1/s, proportional gain toward the target
        #   home_speed_max: m/s, cap on homing speed (straight line, direction kept)
        #   home_tolerance: m, in-plane distance counted as arrived
        self.declare_parameter('home_x', 'center')
        self.declare_parameter('home_y', 'max')
        self.declare_parameter('home_z', 'min')
        self.declare_parameter('home_margin', 0.02)
        self.declare_parameter('home_kp', 1.5)
        self.declare_parameter('home_speed_max', 0.05)
        self.declare_parameter('home_tolerance', 0.01)
        self.declare_parameter('home_timeout_s', 30.0)
        self.declare_parameter('home_rate_hz', 30.0)
        self.declare_parameter('home_seed', -1)

        plane = self.get_parameter('plane').value.lower()
        if plane not in ('x', 'y', 'z', 'xy', 'yz', 'xyz'):
            raise ValueError(f"plane must be 'x', 'y', 'z', 'xy', 'yz' or 'xyz', got '{plane}'")
        self._axes = [AXES.index(c) for c in plane]
        # Axes the plane hold pins: two for a line, one for a plane, none for xyz.
        self._held = sorted({0, 1, 2} - set(self._axes))
        if 0 in self._axes and self.get_parameter('reference_frame').value == 'base_link':
            self.get_logger().warn(
                f'{plane} in base_link: base driving does not move the EE in this frame, '
                'so the x bounds will not stop it. Use reference_frame:=odom.')

        self._hold_target = None             # latched EE position (only held axes used)
        self._hold_integral = np.zeros(3)
        self._last_cmd_time = None

        self._homing = False
        self._home_target = None
        self._home_deadline = 0.0
        self._home_done = threading.Event()
        self._home_result = (False, '')
        seed = self.get_parameter('home_seed').value
        self._home_rng = np.random.default_rng(None if seed < 0 else seed)

        self._gripper_closed = None  # last state forwarded; None until the first command
        self._gripper_mode = self.get_parameter('gripper_mode').value.lower()
        if self._gripper_mode not in ('latch', 'velocity'):
            raise ValueError(f"gripper_mode must be 'latch' or 'velocity', got '{self._gripper_mode}'")

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._cmd_pub = self.create_publisher(
            TwistStamped, self.get_parameter('output_topic').value, 10)
        self._gripper_pub = self.create_publisher(
            Bool, self.get_parameter('gripper_topic').value, 10)
        self._gripper_dir_pub = self.create_publisher(
            Int8, self.get_parameter('gripper_dir_topic').value, 10)
        self._cmd_sub = self.create_subscription(
            RelativeMove, self.get_parameter('input_topic').value, self._cmd_cb, 10)

        self._marker_pub = self.create_publisher(MarkerArray, '~/bounds_marker', 1)
        self._marker_timer = self.create_timer(1.0, self._publish_bounds_marker)

        # The service blocks until homing finishes, so it gets its own callback group;
        # the homing timer, command subscription and TF keep running in the default one.
        self._home_timer = self.create_timer(
            1.0 / self.get_parameter('home_rate_hz').value, self._home_step)
        self.create_service(Trigger, '~/home', self._home_cb,
                            callback_group=MutuallyExclusiveCallbackGroup())

        held = f'holding {"".join(AXES[i] for i in self._held)}' if self._held else 'nothing held'
        self.get_logger().info(f'CBF filter ready: {plane}, {held}')

    def _bounds(self, axis):
        c = AXES[axis]
        return (self.get_parameter(f'{c}_min').value,
                self.get_parameter(f'{c}_max').value)

    def _lookup(self, target, source):
        try:
            return self._tf_buffer.lookup_transform(target, source, rclpy.time.Time())
        except Exception as e:
            self.get_logger().warn(f'TF lookup failed: {e}', throttle_duration_sec=2.0)
            return None

    def _get_ee_position(self):
        """Return EE position in reference_frame as an array, or None on failure."""
        t = self._lookup(self.get_parameter('reference_frame').value,
                         self.get_parameter('ee_frame').value)
        if t is None:
            return None
        p = t.transform.translation
        return np.array([p.x, p.y, p.z])

    def _apply_cbf(self, v, pos):
        a = self.get_parameter('cbf_alpha').value
        for i in self._axes:
            lo, hi = self._bounds(i)
            v[i] = _clamp(v[i], -a * (pos[i] - lo), a * (hi - pos[i]))
        return v

    def _apply_plane_hold(self, v, pos):
        n = self._held
        if not n:
            return v
        v[n] = 0.0
        if not self.get_parameter('enable_plane_hold').value:
            return v

        kp = self.get_parameter('hold_kp').value
        ki = self.get_parameter('hold_ki').value
        i_clamp = self.get_parameter('hold_integral_clamp').value
        corr_max = self.get_parameter('hold_correction_max').value

        now = self.get_clock().now()
        dt = None
        if self._last_cmd_time is not None:
            dt = (now - self._last_cmd_time).nanoseconds * 1e-9
        self._last_cmd_time = now

        # Fresh start or long gap: latch the plane/line where the EE is now.
        if self._hold_target is None or dt is None or dt > self.get_parameter('hold_relatch_s').value:
            self._hold_target = pos.copy()
            self._hold_integral[:] = 0.0

        error = self._hold_target[n] - pos[n]
        # Reject stale dt (long gap) — don't integrate over it.
        if ki != 0.0 and dt is not None and 0.0 < dt < 0.2:
            self._hold_integral[n] = np.clip(
                self._hold_integral[n] + error * dt, -i_clamp, i_clamp)

        v[n] = np.clip(kp * error + ki * self._hold_integral[n], -corr_max, corr_max)
        return v

    def _home_position(self, pos):
        """Home target in reference_frame; held axes stay where they are."""
        m = self.get_parameter('home_margin').value
        target = pos.copy()
        for i in self._axes:
            lo, hi = self._bounds(i)
            side = self.get_parameter(f'home_{AXES[i]}').value
            if side == 'min':
                target[i] = lo + m
            elif side == 'max':
                target[i] = hi - m
            elif side == 'center':
                target[i] = 0.5 * (lo + hi)
            elif side == 'random':
                target[i] = self._home_rng.uniform(lo + m, hi - m)
            else:
                raise ValueError(
                    f"home_{AXES[i]} must be 'min', 'max', 'center' or 'random', got '{side}'")
        return target

    def _finish_homing(self, success, message):
        self._publish_cmd(np.zeros(3), np.zeros(3))
        self._homing = False
        self._home_result = (success, message)
        self._home_done.set()
        log = self.get_logger().info if success else self.get_logger().warn
        log(f'Homing: {message}')

    def _home_step(self):
        if not self._homing:
            return
        if time.monotonic() > self._home_deadline:
            self._finish_homing(False, 'timed out')
            return
        pos = self._get_ee_position()
        if pos is None:
            return

        err = np.zeros(3)
        err[self._axes] = (self._home_target - pos)[self._axes]
        dist = np.linalg.norm(err)
        if dist < self.get_parameter('home_tolerance').value:
            self._finish_homing(True, f'reached home ({dist * 1000:.1f} mm)')
            return

        v = self.get_parameter('home_kp').value * err
        speed, vmax = np.linalg.norm(v), self.get_parameter('home_speed_max').value
        if speed > vmax:
            v *= vmax / speed
        v = self._apply_cbf(v, pos)
        v = self._apply_plane_hold(v, pos)
        self._publish_cmd(v, np.zeros(3))

    def _home_cb(self, _req, res):
        if self._homing:
            res.success, res.message = False, 'already homing'
            return res
        pos = self._get_ee_position()
        if pos is None:
            res.success, res.message = False, 'no TF for end effector'
            return res
        try:
            target = self._home_position(pos)
        except ValueError as e:
            res.success, res.message = False, str(e)
            return res

        timeout = self.get_parameter('home_timeout_s').value
        self._home_target = target
        self._home_deadline = time.monotonic() + timeout
        self._home_done.clear()
        self._homing = True
        self.get_logger().info(f'Homing to {np.round(target, 3).tolist()}')

        if not self._home_done.wait(timeout + 2.0):
            self._homing = False
            self._home_result = (False, 'homing timer stalled')
        res.success, res.message = self._home_result
        return res

    def _publish_bounds_marker(self):
        frame = self.get_parameter('reference_frame').value
        lo, hi = np.zeros(3), np.zeros(3)
        for i in self._axes:
            lo[i], hi[i] = self._bounds(i)

        # In plane/line modes the box is flat: draw it at the latched plane/line if
        # available; otherwise at the current EE position; otherwise at 0 as a last resort.
        if self._held:
            ref = self._hold_target if self._hold_target is not None else self._get_ee_position()
            for i in self._held:
                lo[i] = hi[i] = ref[i] if ref is not None else 0.0

        def point(p):
            return Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))

        # Stamp 0 = "use the latest TF". In odom, a now-stamp makes RViz wait for an
        # odom->base_link transform at that exact time, which never comes if the
        # laptop clock is ahead of the robot's, and the marker is silently dropped.
        stamp = rclpy.time.Time().to_msg()

        outline = Marker()
        outline.header.frame_id = frame
        outline.header.stamp = stamp
        outline.ns = 'cbf_bounds'
        outline.id = 0
        outline.type = Marker.LINE_LIST
        outline.action = Marker.ADD
        outline.scale.x = 0.005
        outline.color.r = 0.1
        outline.color.g = 0.9
        outline.color.b = 0.2
        outline.color.a = 1.0
        outline.pose.orientation.w = 1.0
        # 12 box edges: corner b has bit k set when it sits at hi on axis k; join each
        # corner to its neighbour along every axis where it sits at lo. A flat box just
        # draws some edges twice and some with zero length.
        corners = [np.where([(b >> k) & 1 for k in range(3)], hi, lo) for b in range(8)]
        for b in range(8):
            for k in range(3):
                if not (b >> k) & 1:
                    outline.points += [point(corners[b]), point(corners[b | 1 << k])]

        plane = Marker()
        plane.header.frame_id = frame
        plane.header.stamp = stamp
        plane.ns = 'cbf_bounds'
        plane.id = 1
        plane.type = Marker.CUBE
        plane.action = Marker.ADD
        plane.pose.position = point(0.5 * (lo + hi))
        plane.pose.orientation.w = 1.0
        plane.scale.x, plane.scale.y, plane.scale.z = map(float, np.maximum(hi - lo, 1e-3))
        plane.color.r = 0.1
        plane.color.g = 0.6
        plane.color.b = 1.0
        plane.color.a = 0.15

        self._marker_pub.publish(MarkerArray(markers=[outline, plane]))

    def _forward_gripper(self, gripper):
        if self._gripper_mode == 'velocity':
            if gripper not in (RelativeMove.GRIPPER_OPEN, RelativeMove.GRIPPER_CLOSED,
                               RelativeMove.GRIPPER_HOLD):
                self.get_logger().warn(f'Unknown gripper command {gripper}', throttle_duration_sec=2.0)
                gripper = RelativeMove.GRIPPER_HOLD
            # Every message, so ee_velocity's watchdog stops the gripper when they stop
            self._gripper_dir_pub.publish(Int8(data=int(gripper)))
            return
        if gripper == RelativeMove.GRIPPER_HOLD:
            return
        if gripper not in (RelativeMove.GRIPPER_OPEN, RelativeMove.GRIPPER_CLOSED):
            self.get_logger().warn(f'Unknown gripper command {gripper}', throttle_duration_sec=2.0)
            return
        closed = gripper == RelativeMove.GRIPPER_CLOSED
        if closed != self._gripper_closed:
            self._gripper_closed = closed
            self._gripper_pub.publish(Bool(data=closed))
            self.get_logger().info(f'Gripper -> {"closed" if closed else "open"}')

    def _cmd_cb(self, msg: RelativeMove):
        # Gripper goes first so it still works while homing or without EE TF.
        self._forward_gripper(msg.gripper)
        if self._homing:
            return
        pos = self._get_ee_position()
        if pos is None:
            return

        v = np.array([msg.dx, msg.dy, msg.dz])
        v = self._apply_cbf(v, pos)
        v = self._apply_plane_hold(v, pos)
        w = np.array([0.0, 0.0, msg.dtheta])
        self._publish_cmd(v, w)

    def _publish_cmd(self, v, w):
        ref = self.get_parameter('reference_frame').value
        if ref != 'base_link':
            t = self._lookup('base_link', ref)
            if t is None:
                return
            R = _quat_to_rot(t.transform.rotation)
            v, w = R @ v, R @ w

        out = TwistStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'base_link'
        out.twist.linear.x, out.twist.linear.y, out.twist.linear.z = map(float, v)
        out.twist.angular.x, out.twist.angular.y, out.twist.angular.z = map(float, w)
        self._cmd_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = CBFFilter()
    try:
        rclpy.spin(node, executor=MultiThreadedExecutor())
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
