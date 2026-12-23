import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


# URDF dimensions in meters
HIP_OFFSET_Z = 0.0562
L1 = 0.0805
L2 = 0.0557


def forward_kinematics(q2, q3):
    """Foot position using the URDF joint-origin transforms."""
    x = 0.0
    z = -HIP_OFFSET_Z

    # Knee joint origin, rotated by hip pitch
    a = q2
    x += math.cos(a) * (-0.0002) + math.sin(a) * (-L1)
    z += -math.sin(a) * (-0.0002) + math.cos(a) * (-L1)

    # Ankle joint origin, rotated by hip pitch + knee
    a = q2 + q3
    x += math.cos(a) * 0.0002 + math.sin(a) * (-L2)
    z += -math.sin(a) * 0.0002 + math.cos(a) * (-L2)

    return x, z


def inverse_kinematics(target_x, target_z):
    """Numerical planar IK. Hip roll and ankle roll remain zero."""
    q2 = 0.2
    q3 = -1.0

    for _ in range(100):
        x, z = forward_kinematics(q2, q3)
        ex = target_x - x
        ez = target_z - z

        if math.hypot(ex, ez) < 1e-7:
            if not (-1.0 <= q2 <= 1.0):
                raise ValueError('Hip pitch is outside its joint limits')
            if not (-1.5 <= q3 <= 1.5):
                raise ValueError('Knee is outside its joint limits')
            return q2, q3

        h = 1e-6
        x2, z2 = forward_kinematics(q2 + h, q3)
        x3, z3 = forward_kinematics(q2, q3 + h)

        j11 = (x2 - x) / h
        j21 = (z2 - z) / h
        j12 = (x3 - x) / h
        j22 = (z3 - z) / h

        det = j11 * j22 - j12 * j21
        if abs(det) < 1e-10:
            raise ValueError('IK solution is singular')

        dq2 = (ex * j22 - ez * j12) / det
        dq3 = (j11 * ez - j21 * ex) / det

        q2 += dq2
        q3 += dq3

    raise ValueError('Could not find an IK solution for this target')


class IKController(Node):

    def __init__(self):
        super().__init__('ik_controller')

        self.publisher = self.create_publisher(
            Float64MultiArray,
            '/left_leg_controller/commands',
            10
        )

        self.subscription = self.create_subscription(
            Float64MultiArray,
            '/foot_target',
            self.target_callback,
            10
        )

        self.current = [0.0, 0.0, 0.0, 0.0]
        self.start = self.current.copy()
        self.goal = self.current.copy()
        self.step = 0
        self.total_steps = 20
        self.moving = False

        self.timer = self.create_timer(0.05, self.publish_motion)

        self.get_logger().info(
            'IK Controller ready. Send [x, z] to /foot_target in meters.'
        )

    def target_callback(self, msg):
        if len(msg.data) < 2:
            self.get_logger().error('Target must contain [x, z]')
            return

        target_x = float(msg.data[0])
        target_z = float(msg.data[1])

        try:
            q2, q3 = inverse_kinematics(target_x, target_z)
        except ValueError as error:
            self.get_logger().error(str(error))
            return

        self.start = self.current.copy()
        self.goal = [0.0, q2, q3, 0.0]
        self.step = 0
        self.moving = True

        self.get_logger().info(
            f'Target: x={target_x:.3f}, z={target_z:.3f} m | '
            f'IK: hip_pitch={q2:.3f}, knee={q3:.3f} rad'
        )

    def publish_motion(self):
        if not self.moving:
            return

        self.step += 1
        t = min(self.step / self.total_steps, 1.0)

        # Smooth interpolation between current and target joint angles
        s = 3.0 * t**2 - 2.0 * t**3

        command = [
            a + (b - a) * s
            for a, b in zip(self.start, self.goal)
        ]

        msg = Float64MultiArray()
        msg.data = command
        self.publisher.publish(msg)

        if t >= 1.0:
            self.current = self.goal.copy()
            self.moving = False
            self.get_logger().info('IK target reached')


def main(args=None):
    rclpy.init(args=args)
    node = IKController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
