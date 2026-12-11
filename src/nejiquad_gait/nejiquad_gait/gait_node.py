"""Gait node: cmd_vel -> foot targets -> IK -> 12 joint positions.

Current state: stands up from the sit pose with a smooth ramp and holds.
TODO: trot gait (Bezier swing), body pose commands, IMU levelling.
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

from nejiquad_gait.leg_kinematics import LegGeometry, inverse_kinematics

# Leg order must match the controller joint order: fl, fr, rl, rr.
LEG_SIDES = (1, -1, 1, -1)


class GaitNode(Node):

    def __init__(self):
        super().__init__('gait_node')
        self.geom = LegGeometry(
            roll_to_pitch_y=self.declare_parameter('roll_to_pitch_y', 0.040).value,
            thigh=self.declare_parameter('thigh_length', 0.100).value,
            shank=self.declare_parameter('shank_length', 0.110).value,
        )
        self.sit_height = self.declare_parameter('sit_height', 0.12).value
        self.stand_height = self.declare_parameter('stand_height', 0.18).value
        self.stand_time = self.declare_parameter('stand_up_time', 3.0).value
        rate_hz = self.declare_parameter('rate_hz', 50.0).value

        self.pub = self.create_publisher(Float64MultiArray, 'leg_controller/commands', 10)
        self.cmd_vel = Twist()
        self.create_subscription(Twist, 'cmd_vel', self._on_cmd_vel, 10)
        self.start = self.get_clock().now()
        self.create_timer(1.0 / rate_hz, self._on_timer)

    def _on_cmd_vel(self, msg: Twist) -> None:
        self.cmd_vel = msg

    def _on_timer(self) -> None:
        t = (self.get_clock().now() - self.start).nanoseconds * 1e-9
        a = min(max(t / self.stand_time, 0.0), 1.0)
        s = 0.5 - 0.5 * math.cos(math.pi * a)  # smooth 0 -> 1
        height = self.sit_height + (self.stand_height - self.sit_height) * s

        data = []
        for side in LEG_SIDES:
            foot = (0.0, side * self.geom.roll_to_pitch_y, -height)
            q = inverse_kinematics(self.geom, side, foot)
            if q is None:
                self.get_logger().error(f'IK failed (height {height:.3f})',
                                        throttle_duration_sec=1.0)
                return
            data.extend(q)
        self.pub.publish(Float64MultiArray(data=data))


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
