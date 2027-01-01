"""Gait node: cmd_vel + body_pose -> trot gait -> IK -> 12 joint positions.

Subscribes
  cmd_vel   geometry_msgs/Twist  linear.x, linear.y [m/s], angular.z [rad/s]. Zeroed when no
                                 message arrives for ``cmd_vel_timeout`` seconds.
  body_pose geometry_msgs/Pose   body shift / height / tilt relative to the standing pose:
                                 position.x, .y [m], position.z = height change (+ = up) [m],
                                 orientation = roll / pitch / yaw. Held until the next message.
Publishes
  leg_controller/commands  std_msgs/Float64MultiArray  joint angles (neutral = 0)
  gait/state               std_msgs/String             stand_up / stand / walk
  gait/type                std_msgs/String             gait in use: trot / walking_trot / crawl
Parameters changeable at run time
  gait   trot / walking_trot / crawl. A change while walking takes effect at the next stop.
  Other parameters are read at start-up only (a change is rejected: restart the node).
  With ``preview:=true`` (RViz without ros2_control):
  joint_states             sensor_msgs/JointState
  tf odom -> base_footprint (dead reckoning from the command)

Limits (speed, pose range, joint ranges, servo speed) are applied inside GaitController, so every
source (joystick GUI, teleop, Nav2) goes through the same checks.
"""

import dataclasses
import math

import rclpy
from geometry_msgs.msg import Pose, TransformStamped, Twist
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String
from tf2_ros import TransformBroadcaster

from nejiquad_gait.gait import GAITS, BodyPose, GaitController, GaitParams
from nejiquad_gait.leg_kinematics import LegGeometry


class GaitNode(Node):

    def __init__(self):
        super().__init__('gait_node')
        geom = LegGeometry(
            roll_to_pitch_y=self.declare_parameter('roll_to_pitch_y', 0.0732).value,
            roll_to_pitch_z=self.declare_parameter('roll_to_pitch_z', -0.010).value,
            thigh=self.declare_parameter('thigh_length', 0.100).value,
            shank=self.declare_parameter('shank_length', 0.11435).value,
            neutral_pitch=math.radians(self.declare_parameter('neutral_pitch_deg', 38.0).value),
            neutral_knee=math.radians(self.declare_parameter('neutral_knee_deg', -72.1).value),
        )
        values = {}
        for f in dataclasses.fields(GaitParams):
            if isinstance(f.default, str):
                values[f.name] = str(self.declare_parameter(f.name, f.default).value)
                continue
            default = f.default if f.default is not None else 0.0  # stand_height 0 = neutral
            values[f.name] = float(self.declare_parameter(f.name, float(default)).value)
        params = GaitParams(**values)
        self.gait = GaitController(geom, params)  # raises ValueError on unusable values
        self.get_logger().info(f'gait: {params.gait}')
        self.get_logger().info(
            f'stand height {self.gait.stand_height * 1000:.0f} mm (hip -> foot)')

        rate_hz = self.declare_parameter('rate_hz', 50.0).value
        self.cmd_timeout = self.declare_parameter('cmd_vel_timeout', 0.5).value
        self.preview = self.declare_parameter('preview', False).value

        self.pub = self.create_publisher(Float64MultiArray, 'leg_controller/commands', 10)
        self.state_pub = self.create_publisher(String, 'gait/state', 10)
        self.type_pub = self.create_publisher(String, 'gait/type', 10)
        if self.preview:
            self.js_pub = self.create_publisher(JointState, 'joint_states', 10)
            self.tf = TransformBroadcaster(self)

        self.cmd = (0.0, 0.0, 0.0)
        self.cmd_stamp = None
        self.pose = BodyPose()
        self.last_state = ''
        self.create_subscription(Twist, 'cmd_vel', self._on_cmd_vel, 10)
        self.create_subscription(Pose, 'body_pose', self._on_body_pose, 10)
        self.dt = 1.0 / rate_hz
        self.create_timer(self.dt, self._on_timer)
        self.add_on_set_parameters_callback(self._on_set_parameters)

    def _on_set_parameters(self, params) -> SetParametersResult:
        for prm in params:
            if prm.name != 'gait':
                return SetParametersResult(
                    successful=False,
                    reason=f'{prm.name} is read at start-up only; restart gait_node')
            if prm.value not in GAITS:
                return SetParametersResult(
                    successful=False, reason=f'gait must be one of {", ".join(GAITS)}')
        for prm in params:
            now = self.gait.set_gait(prm.value)
            self.get_logger().info(
                f'gait: {prm.value}' if now else f'gait: {prm.value} after the robot stops')
        return SetParametersResult(successful=True)

    def _on_cmd_vel(self, msg: Twist) -> None:
        self.cmd = (msg.linear.x, msg.linear.y, msg.angular.z)
        self.cmd_stamp = self.get_clock().now()

    def _on_body_pose(self, msg: Pose) -> None:
        q = msg.orientation
        if q.x == 0.0 and q.y == 0.0 and q.z == 0.0 and q.w == 0.0:
            roll = pitch = yaw = 0.0  # unset quaternion
        else:
            roll, pitch, yaw = _quat_to_rpy(q.x, q.y, q.z, q.w)
        p = msg.position
        self.pose = BodyPose(p.x, p.y, p.z, roll, pitch, yaw)

    def _on_timer(self) -> None:
        now = self.get_clock().now()
        cmd = self.cmd
        if self.cmd_stamp is None or (now - self.cmd_stamp).nanoseconds * 1e-9 > self.cmd_timeout:
            cmd = (0.0, 0.0, 0.0)
        out = self.gait.update(self.dt, cmd, self.pose)

        if any(out.ik_failed):
            self.get_logger().warn('foot target out of reach, pulled back',
                                   throttle_duration_sec=1.0)
        self.pub.publish(Float64MultiArray(data=out.joints))
        if out.state != self.last_state:
            self.get_logger().info(f'gait state: {out.state}')
            self.last_state = out.state
        self.state_pub.publish(String(data=out.state))
        self.type_pub.publish(String(data=self.gait.gait))

        if self.preview:
            stamp = now.to_msg()
            js = JointState()
            js.header.stamp = stamp
            js.name = self.gait.joint_names()
            js.position = out.joints
            self.js_pub.publish(js)
            x, y, yaw = self.gait.odom
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = 'odom'
            tf.child_frame_id = 'base_footprint'
            tf.transform.translation.x = x
            tf.transform.translation.y = y
            tf.transform.rotation.z = math.sin(yaw / 2)
            tf.transform.rotation.w = math.cos(yaw / 2)
            self.tf.sendTransform(tf)


def _quat_to_rpy(x, y, z, w):
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def main(args=None):
    rclpy.init(args=args)
    node = GaitNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
