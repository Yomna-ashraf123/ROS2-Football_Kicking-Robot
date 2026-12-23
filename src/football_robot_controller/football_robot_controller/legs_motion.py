import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


class LegsMotion(Node):

    def __init__(self):
        super().__init__('legs_motion')

        self.left_pub = self.create_publisher(
            Float64MultiArray,
            '/left_leg_controller/commands', 10)

        self.right_pub = self.create_publisher(
            Float64MultiArray,
            '/right_leg_controller/commands', 10)

        # Small synchronized movement
        self.positions = [
            [0.0, 0.0, 0.0, 0.0],
            [0.0, 0.04, -0.08, 0.0],
            [0.0, 0.0, 0.0, 0.0],
        ]

        self.segment = 0
        self.step = 0
        self.steps = 30

        self.timer = self.create_timer(0.05, self.move)
        self.get_logger().info('Synchronized legs test started')

    def move(self):
        if self.segment >= len(self.positions) - 1:
            self.timer.cancel()
            self.get_logger().info('Test completed')
            return

        start = self.positions[self.segment]
        end = self.positions[self.segment + 1]

        self.step += 1
        t = min(self.step / self.steps, 1.0)
        s = 3*t*t - 2*t*t*t

        command = Float64MultiArray()
        command.data = [
            a + (b-a)*s for a, b in zip(start, end)
        ]

        self.left_pub.publish(command)
        self.right_pub.publish(command)

        if t >= 1.0:
            self.segment += 1
            self.step = 0


def main(args=None):
    rclpy.init(args=args)
    node = LegsMotion()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
