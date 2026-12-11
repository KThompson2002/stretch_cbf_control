import math
import numpy as np
import pinocchio as pin
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import Bool, Int8, String
from geometry_msgs.msg import TwistStamped, TransformStamped, PoseStamped
from sensor_msgs.msg import JointState
from nav_msgs.msg import Path
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

ARM = ["joint_arm_l0", "joint_arm_l1", "joint_arm_l2", "joint_arm_l3"]
WRIST = {"joint_wrist_yaw": "wrist_yaw",
         "joint_wrist_pitch": "wrist_pitch",
         "joint_wrist_roll": "wrist_roll"}
HEAD = {"joint_head_pan": "head_pan", "joint_head_tilt": "head_tilt"}
FINGERS = ["joint_gripper_finger_left", "joint_gripper_finger_right"]


class StretchKinematics:
    def __init__(self, urdf_xml, ee_frame):
        self.model = pin.buildModelFromXML(urdf_xml)
        self.data = self.model.createData()
        self.fid = self.model.getFrameId(ee_frame)
        self.joint_names = list(self.model.names)[1:]
        if self.fid >= self.model.nframes:
            raise ValueError(f"Frame '{ee_frame}' not in URDF")

    def _j(self, name):
        return self.model.joints[self.model.getJointId(name)]

    def limits(self, name):
        j = self._j(name)
        if j.nq == 2:
            return -math.inf, math.inf
        return (float(self.model.lowerPositionLimit[j.idx_q]),
                float(self.model.upperPositionLimit[j.idx_q]))

    def _set(self, q, name, val):
        j = self._j(name)
        if j.nq == 2:  # continuous joint stored as (cos, sin)
            q[j.idx_q:j.idx_q + 2] = [math.cos(val), math.sin(val)]
        else:
            q[j.idx_q] = val

    def update(self, lift, arm, wrist):
        """Returns (J 6x7 in base_link axes about the EE point, EE pose in base_link as pin.SE3)."""
        q = pin.neutral(self.model)
        self._set(q, "joint_lift", lift)
        for n in ARM:
            self._set(q, n, arm / 4.0)
        for n, v in wrist.items():
            self._set(q, n, v)

        pin.computeJointJacobians(self.model, self.data, q)
        pin.updateFramePlacements(self.model, self.data)
        J6 = pin.getFrameJacobian(self.model, self.data, self.fid, pin.LOCAL_WORLD_ALIGNED)
        oMf = self.data.oMf[self.fid]
        p = oMf.translation
        col = lambda n: J6[:, self._j(n).idx_v]
        J = np.column_stack([
            [1, 0, 0, 0, 0, 0],                  # base forward
            [-p[1], p[0], 0, 0, 0, 1],           # base rotation about base_link z
            col("joint_lift"),
            sum(col(n) for n in ARM) / 4.0,      # 4 telescoping segments -> 1 DOF
            *[col(n) for n in WRIST],
        ])
        return J, oMf


class SimBackend:
    """Perfect velocity tracking with URDF joint limits. Good for checking the math, not dynamics."""

    def __init__(self, kin, lift0, arm0, gripper_rad):
        self.kin = kin
        self.q = {"lift": lift0, "arm": arm0, **{n: 0.0 for n in WRIST}}
        self.gripper_rad = gripper_rad  # (open, closed) finger angle for RViz
        self.gripper = gripper_rad[0]
        self.base = [0.0, 0.0, 0.0]  # x, y, theta in odom
        self.qd = np.zeros(7)
        self.last_goal = 0
        lo, hi = kin.limits(ARM[0])
        self.lim = {"lift": kin.limits("joint_lift"), "arm": (4 * lo, 4 * hi),
                    **{n: kin.limits(n) for n in WRIST}}

    def tick(self, dt):
        v, w = self.qd[0], self.qd[1]
        th = self.base[2]
        self.base[0] += v * math.cos(th) * dt
        self.base[1] += v * math.sin(th) * dt
        self.base[2] += w * dt
        for key, vel in zip(["lift", "arm", *WRIST], self.qd[2:]):
            lo, hi = self.lim[key]
            self.q[key] = min(max(self.q[key] + vel * dt, lo), hi)

    def read(self):
        return {"lift": self.q["lift"], "arm": self.q["arm"],
                "wrist": {n: self.q[n] for n in WRIST},
                "head": {n: 0.0 for n in HEAD},
                "gripper": self.gripper,
                "gripper_effort": math.nan,   # no dynamics in sim
                "base": tuple(self.base)}

    def send(self, qd):
        self.qd = np.array(qd, dtype=float)

    def set_gripper(self, closed):
        self.gripper = self.gripper_rad[1] if closed else self.gripper_rad[0]
        return True

    def jog_gripper(self, d, stroke_rate, dt, max_lead=None):
        """Move d (+1 open, -1 close, 0 stop) at stroke_rate (full strokes/s), clamped to open/closed."""
        r_open, r_closed = self.gripper_rad
        self.gripper += d * stroke_rate * dt * (r_open - r_closed)
        self.gripper = min(max(self.gripper, min(r_open, r_closed)), max(r_open, r_closed))
        return True

    def hold_wrist(self, pose):
        for n, v in pose.items():
            lo, hi = self.lim[n]
            self.q[n] = min(max(v, lo), hi)

    def runstopped(self):
        return False

    def stop(self):
        self.qd[:] = 0.0

class HardwareBackend:
    def __init__(self, gripper_pos, gripper_rad):
        import stretch_body.robot
        self.r = stretch_body.robot.Robot()
        if not self.r.startup():
            raise RuntimeError("Stretch Body startup failed (is another process using the robot?)")
        if not self.r.is_calibrated():
            self.r.stop()
            raise RuntimeError("Robot is not homed. Run stretch_robot_home.py first.")
        self.gripper_pos = gripper_pos  # (open, closed) in Stretch Body gripper units
        self.gripper_rad = gripper_rad  # (open, closed) finger angle for RViz
        self.gripper = self.r.end_of_arm.get_joint("stretch_gripper")  # None if no gripper
        self.wrist_held = False
        self.jog_target = None  # gripper target while jogging; None when stopped
        self.effort_key = None  # gripper status key holding effort; found on the first read
        self.effort_missing = False
        self.last_goal = 0

    def _finger_rad(self, pct):
        # status["pos"] is the motor angle, not the finger angle, so map pos_pct linearly
        # from the commanded open/closed positions onto the display angles.
        (p_open, p_closed), (r_open, r_closed) = self.gripper_pos, self.gripper_rad
        return r_closed + (pct - p_closed) * (r_open - r_closed) / (p_open - p_closed)

    def _gripper_effort(self):
        """Gripper motor effort from Stretch Body (about % of max current; sign follows the
        motor direction), or NaN if there is no gripper or its status has no effort key."""
        if self.gripper is None or self.effort_missing:
            return math.nan
        st = self.gripper.status
        if self.effort_key is None:
            self.effort_key = next((k for k in ("effort", "effort_pct") if k in st), None)
            if self.effort_key is None:
                self.effort_missing = True
                print("[ee_velocity] gripper status has no 'effort'/'effort_pct' key; "
                      f"publishing NaN effort. Keys: {sorted(st)}")
                return math.nan
        return float(st[self.effort_key])

    def tick(self, dt):
        pass

    def read(self):
        r = self.r
        b = r.base.status
        return {"lift": r.lift.status["pos"], "arm": r.arm.status["pos"],
                "wrist": {n: r.end_of_arm.get_joint(s).status["pos"] for n, s in WRIST.items()},
                "head": {n: r.head.get_joint(s).status["pos"] for n, s in HEAD.items()},
                "gripper": self._finger_rad(self.gripper.status["pos_pct"]) if self.gripper else 0.0,
                "gripper_effort": self._gripper_effort(),
                "base": (b["x"], b["y"], b["theta"])}

    def send(self, qd):
        r = self.r
        r.base.set_velocity(qd[0], qd[1])
        r.lift.set_velocity(qd[2])
        r.arm.set_velocity(qd[3])
        # A velocity command would switch a held wrist servo out of position mode.
        if not self.wrist_held:
            for v, s in zip(qd[4:], WRIST.values()):
                r.end_of_arm.get_joint(s).set_velocity(v)
        r.push_command()

    def set_gripper(self, closed):
        if self.gripper is None:
            return False
        # Position command, not velocity. Push now: step() stops calling send() while idle.
        self.jog_target = None
        self.r.end_of_arm.move_to("stretch_gripper",
                                  self.gripper_pos[1] if closed else self.gripper_pos[0])
        self.r.push_command()
        return True

    def jog_gripper(self, d, stroke_rate, dt, max_lead=10.0):
        """
        Move d (+1 open, -1 close, 0 stop) at stroke_rate (full strokes/s) by
        stepping a position target, clamped to the open/closed positions (the
        hard limits). The target may lead the measured position by at most
        max_lead gripper units, so closing on an object can't wind it up and
        reversing responds at once. d == 0 holds the measured position.
        """
        if self.gripper is None:
            return False
        p_open, p_closed = self.gripper_pos
        lo, hi = min(p_open, p_closed), max(p_open, p_closed)
        measured = float(self.gripper.status["pos_pct"])
        if d == 0:
            # target = min(max(measured, lo), hi)
            self.jog_target = None # keep last goal
            return True
        if self.jog_target is None:
            start = self.last_goal if self.last_goal is not None else measured
            self.jog_target = min(max(start, measured - max_lead), measured + max_lead)
        # calculate step
        step = d * stroke_rate * dt * (p_open - p_closed)
        target = min(max(self.jog_target + step, measured - max_lead), measured + max_lead)
        self.jog_target = self.last_goal = min(max(target, lo), hi)
        self.r.end_of_arm.move_to("stretch_gripper", target)
        self.r.push_command()
        return True

    def hold_wrist(self, pose):
        # Position commands; the servos then actively hold the pose.
        for n, v in pose.items():
            self.r.end_of_arm.move_to(WRIST[n], v)
        self.r.push_command()
        self.wrist_held = True

    def runstopped(self):
        return bool(self.r.pimu.status.get("runstop_event", False))

    def stop(self):
        try:
            self.send(np.zeros(7))
        finally:
            self.r.stop()


class EEVelocityNode(Node):
    def __init__(self):
        super().__init__("ee_velocity")
        self.declare_parameter("sim", True)
        self.declare_parameter("ee_frame", "link_grasp_center")
        self.declare_parameter("rate_hz", 30.0)
        self.declare_parameter("cmd_timeout", 0.25)
        self.declare_parameter("damping", 0.05)
        self.declare_parameter("use_base", True)
        # False: base only drives forward/back, so EE x maps to the base, y to the arm, z to the lift.
        self.declare_parameter("use_base_rotation", True)
        self.declare_parameter("joint_weights", [4.0, 4.0, 1.0, 1.0, 1.0, 1.0, 1.0])
        self.declare_parameter("vel_limits", [0.10, 0.30, 0.10, 0.10, 1.0, 1.0, 1.0])
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("publish_odom_tf", True)
        self.declare_parameter("sim_initial_lift", 0.6)
        self.declare_parameter("sim_initial_arm", 0.1)
        self.declare_parameter("urdf_path", "")
        self.declare_parameter("gripper_open_pos", 100.0)      # Stretch Body gripper units (~-100..100)
        self.declare_parameter("gripper_closed_pos", 0.0)
        self.declare_parameter("gripper_open_rad", 0.2)       # finger angle shown in RViz
        self.declare_parameter("gripper_closed_rad", 0.0)
        # ~/gripper_dir jogging (velocity gripper mode): speed in Stretch Body gripper
        # units/s, and how far the target may lead the measured position (anti-windup).
        self.declare_parameter("gripper_speed", 200.0)
        self.declare_parameter("gripper_max_lead", 60.0)
        # Hold the wrist at a fixed pose instead of using it in the IK. Yaw/pitch/roll [rad].
        self.declare_parameter("hold_wrist", True)
        self.declare_parameter("wrist_hold_pose", [0.0, 0.0, 1.57])
        # self.declare_parameter("kin", None)
        # self.declare_parameter("backend", None)

        self.sim = self.get_parameter('sim').get_parameter_value().bool_value
        self.ee_frame = self.get_parameter('ee_frame').get_parameter_value().string_value
        self.rate = self.get_parameter('rate_hz').get_parameter_value().double_value
        self.timeout = self.get_parameter('cmd_timeout').get_parameter_value().double_value
        self.lam = self.get_parameter('damping').get_parameter_value().double_value
        self.use_base = self.get_parameter('use_base').get_parameter_value().bool_value
        self.use_base_rotation = self.get_parameter('use_base_rotation').get_parameter_value().bool_value
        self.weights = np.array(self.get_parameter('joint_weights').value, dtype=float)
        self.vmax = np.array(self.get_parameter('vel_limits').value, dtype=float)
        self.odom_frame = self.get_parameter('odom_frame').get_parameter_value().string_value
        self.publish_odom_tf = self.get_parameter('publish_odom_tf').get_parameter_value().bool_value
        self.sim_initial_lift = self.get_parameter('sim_initial_lift').get_parameter_value().double_value
        self.sim_initial_arm = self.get_parameter('sim_initial_arm').get_parameter_value().double_value
        self.sim_init = (self.sim_initial_lift, self.sim_initial_arm)
        self.kin = None
        self.backend = None
        self.urdf = self.get_parameter('urdf_path').get_parameter_value().string_value
        self.gripper_pos = (self.get_parameter('gripper_open_pos').value,
                            self.get_parameter('gripper_closed_pos').value)
        self.gripper_rad = (self.get_parameter('gripper_open_rad').value,
                            self.get_parameter('gripper_closed_rad').value)
        stroke = abs(self.gripper_pos[0] - self.gripper_pos[1])
        self.grip_stroke_rate = (self.get_parameter('gripper_speed').value / stroke) if stroke > 0 else 0.0
        self.grip_max_lead = float(self.get_parameter('gripper_max_lead').value)
        self.hold_wrist = self.get_parameter('hold_wrist').get_parameter_value().bool_value
        self.wrist_hold_pose = dict(zip(WRIST, self.get_parameter('wrist_hold_pose').value))
        self.dt = 1.0 / self.rate

        self.twist = np.zeros(6)
        self.twist_frame = "base_link"
        self.last_cmd = self.get_clock().now()
        self.moving = False
        # Velocity gripper: direction from ~/gripper_dir, expiring after cmd_timeout
        self.grip_dir = 0
        self.grip_dir_time = None   # None until the first ~/gripper_dir message
        self.grip_moving = False

        self.create_subscription(TwistStamped, "~/ee_cmd_vel", self.on_twist, 10)
        self.create_subscription(Bool, "~/gripper_cmd", self.on_gripper, 10)  # true = closed
        # +1 open, -1 close, 0 stop; must be republished faster than cmd_timeout
        self.create_subscription(Int8, "~/gripper_dir", self.on_gripper_dir, 10)
        self.js_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.path_pub = self.create_publisher(Path, "~/ee_path", 10)

        self.tf = TransformBroadcaster(self)

        self.create_service(Trigger, "~/stop", self.on_stop)
        self.path = Path()
        self.path.header.frame_id = self.odom_frame
        self.create_timer(self.dt, self.step)

        # robot_state_publisher publishes /robot_description latched (transient local)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/robot_description", self.on_description, qos)
        self.get_logger().info("Waiting for /robot_description ...")

    def on_description(self, msg):
        if self.kin is None:
            self.init_model(msg.data, "/robot_description")

    def init_model(self, xml, source):
        self.kin = StretchKinematics(xml, self.ee_frame)
        self.backend = (SimBackend(self.kin, *self.sim_init, self.gripper_rad) if self.sim
                        else HardwareBackend(self.gripper_pos, self.gripper_rad))
        self.get_logger().info(f"Kinematics loaded from {source} ({len(self.kin.joint_names)} joints)")
        if self.hold_wrist:
            self.backend.hold_wrist(self.wrist_hold_pose)
            self.get_logger().info(f"Holding wrist at {self.wrist_hold_pose}")

    # ---------------- callbacks ----------------
    def on_twist(self, msg):
        t = msg.twist
        self.twist = np.array([t.linear.x, t.linear.y, t.linear.z,
                                t.angular.x, t.angular.y, t.angular.z])
        self.twist_frame = msg.header.frame_id or "base_link"
        self.last_cmd = self.get_clock().now()

    def on_gripper(self, msg):
        if self.backend is None:
            self.get_logger().warn("Gripper command ignored: model not loaded yet")
            return
        if self.backend.runstopped():
            self.get_logger().warn("Gripper command ignored: runstopped")
            return
        self.grip_dir, self.grip_moving = 0, False   # a position command ends any jog
        if not self.backend.set_gripper(msg.data):
            self.get_logger().warn("Gripper command ignored: no stretch_gripper on end of arm")
            return
        self.get_logger().info(f"Gripper {'closing' if msg.data else 'opening'}")

    def on_gripper_dir(self, msg):
        self.grip_dir = int(np.sign(msg.data))
        self.grip_dir_time = self.get_clock().now()

    def step_gripper(self, now):
        """Jog the gripper per ~/gripper_dir; stop once it goes stale. No-op in latch mode."""
        if self.grip_dir_time is None:
            return
        stale = (now - self.grip_dir_time).nanoseconds * 1e-9 > self.timeout
        d = 0 if stale or self.backend.runstopped() else self.grip_dir
        if d != 0:
            self.backend.jog_gripper(d, self.grip_stroke_rate, self.dt, self.grip_max_lead)
            self.grip_moving = True
        elif self.grip_moving:
            self.backend.jog_gripper(0, 0.0, self.dt)   # hold where it is
            self.grip_moving = False

    def on_stop(self, _req, res):
        self.twist[:] = 0.0
        if self.backend:
            self.backend.send(np.zeros(7))
        self.moving = False
        self.path.poses.clear()
        res.success, res.message = True, "stopped, trail cleared"
        return res

    # ---------------- control loop ----------------
    def step(self):
        if self.backend is None:
            return
        self.backend.tick(self.dt)
        s = self.backend.read()
        J, oMf = self.kin.update(s["lift"], s["arm"], s["wrist"])
        now = self.get_clock().now()
        self.publish_state(s, oMf, now)
        self.step_gripper(now)   # before the twist early-return: jogs while the arm is idle

        stale = (now - self.last_cmd).nanoseconds * 1e-9 > self.timeout
        if stale or self.backend.runstopped() or not np.any(self.twist):
            if self.moving:
                self.backend.send(np.zeros(7))
                self.moving = False
            return

        x = self.twist.copy()
        if self.twist_frame == self.ee_frame:          # gripper-frame twist -> base axes
            R = oMf.rotation
            x[:3], x[3:] = R @ x[:3], R @ x[3:]
        elif self.twist_frame != "base_link":
            self.get_logger().warn(f"Unsupported frame '{self.twist_frame}'", throttle_duration_sec=2.0)
            return

        if not self.use_base:
            J[:, 0:2] = 0.0
        if not self.use_base_rotation:
            J[:, 1] = 0.0
        if self.hold_wrist:
            J[:, 4:] = 0.0                               # wrist held in position mode

        Winv = np.diag(1.0 / self.weights)               # weighted damped least squares
        qd = Winv @ J.T @ np.linalg.solve(J @ Winv @ J.T + self.lam**2 * np.eye(6), x)

        scale = np.max(np.abs(qd) / self.vmax)            # uniform scaling keeps direction
        if scale > 1.0:
            qd /= scale

        self.backend.send(qd)
        self.moving = True


    # ---------------- publishing ----------------
    def publish_state(self, s, oMf, now):
        stamp = now.to_msg()

        js = JointState()
        js.header.stamp = stamp
        # Publish EVERY movable URDF joint (wheels, fingers, ...), or robot_state_publisher
        # can't compute TF for those links and RViz shows them as missing.
        known = {"joint_lift": s["lift"], **{n: s["arm"] / 4.0 for n in ARM},
                 **s["wrist"], **s["head"], **{n: s["gripper"] for n in FINGERS}}
        js.name = self.kin.joint_names
        js.position = [float(known.get(n, 0.0)) for n in js.name]
        # Effort is measured only for the gripper (both fingers share its motor); NaN elsewhere.
        # It must be empty or the same length as name, so every joint gets an entry.
        effort = {n: s.get("gripper_effort", math.nan) for n in FINGERS}
        js.effort = [float(effort.get(n, math.nan)) for n in js.name]
        self.js_pub.publish(js)

        bx, by, bth = s["base"]
        if self.publish_odom_tf:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.odom_frame
            t.child_frame_id = "base_link"
            t.transform.translation.x, t.transform.translation.y = bx, by
            t.transform.rotation.z, t.transform.rotation.w = math.sin(bth / 2), math.cos(bth / 2)
            self.tf.sendTransform(t)

        # EE trail in odom: lets you see whether a "straight line" command really is straight
        odom_T_base = pin.SE3(pin.utils.rpyToMatrix(0, 0, bth), np.array([bx, by, 0.0]))
        ee = odom_T_base * oMf
        pt = ee.translation
        last = self.path.poses[-1].pose.position if self.path.poses else None
        if last is None or np.linalg.norm(pt - [last.x, last.y, last.z]) > 0.002:
            ps = PoseStamped()
            ps.header.frame_id = self.odom_frame
            ps.header.stamp = stamp
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = map(float, pt)
            qx, qy, qz, qw = pin.Quaternion(ee.rotation).coeffs()
            ps.pose.orientation.x, ps.pose.orientation.y = float(qx), float(qy)
            ps.pose.orientation.z, ps.pose.orientation.w = float(qz), float(qw)
            self.path.poses.append(ps)
            del self.path.poses[:-3000]
        self.path.header.stamp = stamp
        self.path_pub.publish(self.path)

    def shutdown(self):
        if self.backend:
            self.backend.stop()


def main(args=None):
    """Entry point for the ball_track node."""
    rclpy.init(args=args)
    node = EEVelocityNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()          # zero velocities + release Stretch Body on hardware
        node.destroy_node()
        rclpy.try_shutdown()



if __name__ == '__main__':
    import sys
    main(sys.argv)
