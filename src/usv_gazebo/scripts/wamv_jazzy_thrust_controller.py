#!/usr/bin/env python3
"""WAM-V motion driver for ROS2 Jazzy + Gazebo Harmonic.

Why this is kinematic (not wrench-based)
----------------------------------------
The Gazebo Harmonic system plugin PosePublisher is NOT loaded when a model is
spawned via `ros_gz_sim create` with the URDF passed as a `string` parameter.
The bridged topic /world/ocean_wamv/model/wam_v/pose therefore has no publisher,
so a controller that waits for Gazebo pose never publishes /odom, the EKF never
emits odom->base_link, and Nav2 stalls with "Invalid frame ID odom".

This node uses the same proven approach as the main-branch usv_kinematic_driver:
integrate /cmd_vel into (x, y, yaw), publish /odom directly, and push the model
pose back to Gazebo via the bridged /world/ocean_wamv/set_pose service (already
used by dynamic_obstacle_jazzy.py, so it is confirmed available). The boat's
visual position and /odom stay in sync, which is what Nav2 needs for closed-loop
navigation.

Propeller spin and steering (rudder angle)
------------------------------------------
The outboard engines are `continuous` joints about Z (steering), and the
propellers are `continuous` joints about X (spin). No system plugin can be
attached reliably in the URDF `string` spawn path, so the same confirmed
SetEntityPose service drives both directly:

  * steer = clamp(atan2(WHEELBASE * omega, v), -MAX_STEER, MAX_STEER)
    -- both engines yaw together, so the boat visibly leans into the turn;
  * prop_angle integrates from the commanded forward speed
    -- forward spins one way, reverse the other way, idle = still.

The hull motion itself remains kinematic (unicycle integration of /cmd_vel),
so the displayed rudder angle is a faithful visual indicator of the commanded
turn but does not generate the turn through hydrodynamics. True force-based
steering would require the VRX asv_wave_sim buoyancy/wave model (phase 2).

Topics / services
-----------------
  subscribe : /cmd_vel                     geometry_msgs/Twist
  publish   : /odom                        nav_msgs/Odometry  (feeds EKF)
  service   : /world/ocean_wamv/set_pose   ros_gz_interfaces/SetEntityPose
"""
import math
import re
import subprocess
import time

import rclpy
from geometry_msgs.msg import Quaternion, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from ros_gz_interfaces.srv import SetEntityPose
from tf2_ros import TransformBroadcaster


def quaternion_from_yaw(yaw):
    """Quaternion for a rotation about +Z by yaw radians."""
    return Quaternion(x=0.0, y=0.0,
                      z=math.sin(yaw / 2.0),
                      w=math.cos(yaw / 2.0))


def quaternion_from_x(angle):
    """Quaternion for a rotation about +X by angle radians."""
    return Quaternion(x=math.sin(angle / 2.0), y=0.0, z=0.0,
                      w=math.cos(angle / 2.0))


def quat_mul(a, b):
    """Hamilton product a*b of two geometry_msgs/Quaternion values."""
    return Quaternion(
        x=a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        y=a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        z=a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
        w=a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z)


class WamvJazzyThrustController(Node):
    MODEL_TYPE = 2          # Entity.TYPE_MODEL (confirmed working for the hull)
    LINK_TYPE = 3           # Entity.TYPE_LINK
    SET_POSE_SERVICE = '/world/ocean_wamv/set_pose'

    # Link names for the outboard engines and propellers.
    # CRITICAL (verified against gz-sim8 UserCommands.cc::updatePose): the
    # /world/<world>/set_pose service matches an entity by name ONLY against
    # direct children of the world (models). A link is a child of `wam_v`,
    # so BOTH scoped ("wam_v::thruster_port_link") and plain
    # ("thruster_port_link") names FAIL with "Unable to update the pose for
    # entity id [0]". Also, the bridge's Entity->Pose conversion drops the
    # `type` field entirely, so LINK_TYPE=3 has no effect either.
    #
    # The ONLY way to move a link is its numeric entity id (`Pose.id`). We
    # resolve those ids once at startup by parsing `gz model -m <model>`,
    # then send every link pose with entity.id set. See _resolve_link_ids().
    ENGINE_LINKS = ('thruster_port_link',
                    'thruster_starboard_link')
    PROP_LINKS = ('thruster_port_propeller_link',
                  'thruster_starboard_propeller_link')

    # Official VRX WAM-V mount geometry (see wam_v_jazzy.urdf.xacro).
    ENGINE_LOCAL_X = -2.374
    ENGINE_LOCAL_Y = 1.027                 # magnitude, +/- applied per side
    ENGINE_LOCAL_Z = 0.318
    PROP_OFFSET_X = -0.278156              # propeller pose relative to engine
    PROP_OFFSET_Z = -0.509371

    # Steering: bicycle-model rudder angle from the commanded yaw rate.
    STEER_WHEELBASE = 2.374    # engine mount distance aft of the hull origin
    MAX_STEER = 0.6            # rad (~34 deg), keeps the visual within limits

    PROP_SPIN_GAIN = 5.0        # rad of propeller rotation per metre travelled
    PROP_POSE_EVERY = 3         # set thruster poses every N control ticks (~16 Hz)

    def __init__(self):
        super().__init__('wamv_jazzy_thrust_controller')

        self.declare_parameter('model_name', 'wam_v')
        self.declare_parameter('set_pose_service', self.SET_POSE_SERVICE)
        self.declare_parameter('control_rate', 50.0)
        self.declare_parameter('initial_z', 0.30)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')

        # Backward compatibility: the launch file still passes the old
        # wrench/P-control parameters. Declare them so ROS2 does not reject
        # the overrides (they are intentionally unused in kinematic mode).
        for name, default in (
                ('wrench_topic', '/world/ocean_wamv/wrench/persistent'),
                ('pose_topic', '/world/ocean_wamv/model/wam_v/pose'),
                ('kp_linear', 300.0), ('kp_angular', 100.0),
                ('max_force', 200.0), ('max_torque', 150.0),
                ('use_sim_time', True)):
            try:
                self.declare_parameter(name, default)
            except Exception:
                # e.g. use_sim_time already declared by the rclpy base class.
                pass

        self.model_name = str(self.get_parameter('model_name').value)
        self.set_pose_service = str(self.get_parameter('set_pose_service').value)
        self.rate = float(self.get_parameter('control_rate').value)
        self.z = float(self.get_parameter('initial_z').value)
        self.odom_frame = str(self.get_parameter('odom_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)

        # Integrated pose in the odom frame.
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.cmd = Twist()
        self.prop_angle = 0.0
        self.steer = 0.0        # commanded rudder angle (rad), both engines
        self._tick = 0

        self._cmd_sub = self.create_subscription(
            Twist, '/cmd_vel', self._on_cmd, 10)
        self._odom_pub = self.create_publisher(Odometry, '/odom', 10)
        # Publish odom->base_link here, in the same node that produces /odom.
        # The EKF proved unreliable under load (Failed to meet update rate),
        # which left the TF missing and Nav2 reporting "frame odom does not exist".
        # EKF publish_tf has been disabled in ekf.yaml to avoid a double publisher.
        self._tf_broadcaster = TransformBroadcaster(self)
        self._pose_client = self.create_client(
            SetEntityPose, self.set_pose_service)

        self._last_time = self.get_clock().now()
        self._timer = self.create_timer(1.0 / self.rate, self._on_timer)
        self._warn_count = 0
        self._active_service = False
        # Numeric entity ids for the four thruster links. Resolved lazily on
        # the first tick that needs them (Gazebo may not have spawned yet).
        self._link_ids = {}
        self._link_ids_resolved = False
        self._link_ids_last_try = 0.0     # wall clock (time.monotonic)
        self._link_ids_tries = 0

        self.get_logger().info(
            f'WAM-V Jazzy kinematic driver ready: model={self.model_name}, '
            f'rate={self.rate}Hz, set_pose={self.set_pose_service}')
        self.get_logger().warn(
            'Waiting for set_pose service. If this persists the model will '
            'NOT move in Gazebo (only /odom is published).')

    def _on_cmd(self, msg):
        self.cmd = msg

    def _on_timer(self):
        now = self.get_clock().now()
        dt = (now - self._last_time).nanoseconds / 1e9
        self._last_time = now
        # Clamp dt to avoid a huge jump if Gazebo pauses or /clock stalls.
        dt = min(max(dt, 0.0), 0.1)

        v = float(self.cmd.linear.x)
        w = float(self.cmd.angular.z)

        # Unicycle integration using the updated heading.
        self.yaw += w * dt
        self.x += v * math.cos(self.yaw) * dt
        self.y += v * math.sin(self.yaw) * dt
        q = quaternion_from_yaw(self.yaw)

        # Propeller angle tracks commanded forward speed (reverse spins backwards).
        self.prop_angle += v * self.PROP_SPIN_GAIN * dt

        # Rudder angle from the commanded yaw rate (bicycle model). At near-zero
        # speed use full lock in the turn direction so in-place turns still
        # show a visible steering motion. Reverse travel flips the geometry
        # via atan2's quadrant, which is physically correct for an outboard.
        if abs(v) < 0.1:
            target_steer = self.MAX_STEER if w > 0 else (
                -self.MAX_STEER if w < 0 else 0.0)
        else:
            target_steer = math.atan2(self.STEER_WHEELBASE * w, v)
        self.steer = max(-self.MAX_STEER, min(self.MAX_STEER, target_steer))

        # Publish odometry consumed by robot_localization EKF.
        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation = q
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w
        # High-confidence so the EKF tracks the kinematic pose tightly.
        odom.pose.covariance[0] = 1e-3
        odom.pose.covariance[7] = 1e-3
        odom.pose.covariance[35] = 1e-3
        odom.twist.covariance[0] = 1e-3
        odom.twist.covariance[35] = 1e-3
        self._odom_pub.publish(odom)

        # Broadcast the same pose as odom->base_link TF. Doing this in the
        # /odom producer guarantees the transform exists as soon as odometry
        # flows, independent of the EKF's update-rate problems.
        tf_msg = TransformStamped()
        tf_msg.header.stamp = now.to_msg()
        tf_msg.header.frame_id = self.odom_frame
        tf_msg.child_frame_id = self.base_frame
        tf_msg.transform.translation.x = self.x
        tf_msg.transform.translation.y = self.y
        tf_msg.transform.translation.z = 0.0
        tf_msg.transform.rotation = q
        self._tf_broadcaster.sendTransform(tf_msg)

        # Push the integrated pose back to Gazebo so the visible boat follows
        # the same trajectory Nav2 plans against.
        if not self._pose_client.service_is_ready():
            if self._warn_count % int(self.rate * 5) == 0:
                self.get_logger().warn(
                    f'{self.set_pose_service} not ready -> /odom moves but '
                    'Gazebo model stays still. Is the bridge up?')
            self._warn_count += 1
            return

        if not self._active_service:
            self.get_logger().info(f'Using Gazebo service: {self.set_pose_service}')
            self._active_service = True

        req = SetEntityPose.Request()
        req.entity.name = self.model_name
        req.entity.type = self.MODEL_TYPE
        req.pose.position.x = float(self.x)
        req.pose.position.y = float(self.y)
        req.pose.position.z = float(self.z)
        req.pose.orientation = q
        self._pose_client.call_async(req)

        # Drive the two outboard engines (rudder angle) and propellers (spin).
        # Throttled to ~16 Hz to keep the service queue light.
        self._tick += 1
        if self._tick % self.PROP_POSE_EVERY == 0:
            self._resolve_link_ids()
            if self._link_ids_resolved:
                self._set_thruster_poses(q)

    def _resolve_link_ids(self):
        """Query Gazebo for numeric entity ids of the thruster links.

        The set_pose service can only move a link by its numeric id. The ids
        are assigned at spawn time and are stable for a given Gazebo session,
        so we resolve them once from `gz model -m <model>` output:

            - Link [18]
            - Name: thruster_port_link

        Output format (Gz sim 8 model command): each `- Link [N]` line is
        followed within a few lines by `- Name: <link_name>`. We pair them up
        and keep only the four links we drive. If the query fails (Gazebo not
        up yet, or a different CLI version), we retry every 5 s and log once.
        """
        # Use wall clock for retry throttling: sim time may be paused at
        # startup, which would otherwise spin the query every tick.
        now_s = time.monotonic()
        if self._link_ids_resolved or now_s - self._link_ids_last_try < 5.0:
            return
        self._link_ids_last_try = now_s
        self._link_ids_tries += 1

        try:
            out = subprocess.check_output(
                ['gz', 'model', '-m', self.model_name],
                text=True, stderr=subprocess.DEVNULL, timeout=10.0)
        except (OSError, subprocess.SubprocessError) as exc:
            if self._link_ids_tries <= 2 or self._link_ids_tries % 12 == 0:
                self.get_logger().warn(
                    f'gz model query failed ({exc}); will retry. '
                    'Thruster links cannot be moved without numeric ids.')
            return

        wanted = set(self.ENGINE_LINKS) | set(self.PROP_LINKS)
        ids = {}
        pending = None
        for line in out.splitlines():
            m_id = re.search(r'-\s*Link\s*\[(\d+)\]', line)
            if m_id:
                pending = int(m_id.group(1))
                continue
            m_name = re.search(r'-\s*Name:\s*(\S+)', line)
            if m_name and pending is not None:
                name = m_name.group(1)
                if name in wanted:
                    ids[name] = pending
                pending = None

        missing = wanted - set(ids)
        if missing:
            self.get_logger().warn(
                f'gz model did not list ids for: {sorted(missing)}. '
                'Those links will not animate.')
            return

        self._link_ids = ids
        self._link_ids_resolved = True
        self.get_logger().info(
            f'Resolved thruster link ids from gz model: {ids}')

    def _set_thruster_poses(self, hull_q):
        """Set engine (steer) and propeller (steer + spin) world poses.

        Transform chain: world <- Rz(yaw) <- mount offset <- Rz(steer) <- Rx(spin).
        Both engines share the same rudder angle, so they visibly turn together.
        """
        cy = math.cos(self.yaw)
        sy = math.sin(self.yaw)
        cs = math.cos(self.steer)
        ss = math.sin(self.steer)

        q_steer = quaternion_from_yaw(self.steer)
        q_engine = quat_mul(hull_q, q_steer)                    # Rz(yaw+steer)
        q_prop = quat_mul(q_engine,
                          quaternion_from_x(self.prop_angle))   # ... * Rx(spin)

        # Propeller offset expressed in the engine frame, after the engine's
        # own steering rotation: Rz(steer) @ (PROP_OFFSET_X, 0, PROP_OFFSET_Z).
        px_s = self.PROP_OFFSET_X * cs
        py_s = self.PROP_OFFSET_X * ss

        for sign, eng_link, prop_link in (
                (1.0, self.ENGINE_LINKS[0], self.PROP_LINKS[0]),
                (-1.0, self.ENGINE_LINKS[1], self.PROP_LINKS[1])):
            ly = sign * self.ENGINE_LOCAL_Y

            # Engine mount point in the world frame (hull pose + Rz(yaw)*offset).
            ex_w = self.x + self.ENGINE_LOCAL_X * cy - ly * sy
            ey_w = self.y + self.ENGINE_LOCAL_X * sy + ly * cy
            ez_w = self.z + self.ENGINE_LOCAL_Z

            req = SetEntityPose.Request()
            req.entity.id = self._link_ids[eng_link]
            req.entity.type = self.LINK_TYPE
            req.pose.position.x = float(ex_w)
            req.pose.position.y = float(ey_w)
            req.pose.position.z = float(ez_w)
            req.pose.orientation = q_engine
            self._pose_client.call_async(req)

            # Propeller centre = engine centre + Rz(yaw) @ Rz(steer) @ offset.
            req = SetEntityPose.Request()
            req.entity.id = self._link_ids[prop_link]
            req.entity.type = self.LINK_TYPE
            req.pose.position.x = float(ex_w + px_s * cy - py_s * sy)
            req.pose.position.y = float(ey_w + px_s * sy + py_s * cy)
            req.pose.position.z = float(ez_w + self.PROP_OFFSET_Z)
            req.pose.orientation = q_prop
            self._pose_client.call_async(req)


def main(args=None):
    rclpy.init(args=args)
    node = WamvJazzyThrustController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
