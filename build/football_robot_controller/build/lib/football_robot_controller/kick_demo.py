import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


class KickDemo(Node):

    def __init__(self):
        super().__init__('kick_demo')

        self.publisher = self.create_publisher(
            Float64MultiArray,
            '/left_leg_controller/commands',
            10
        )

        self.waypoints = [
            [0.0, 0.0, 0.0, 0.0],
            [0.0, 0.25, -0.25, 0.0],
            [0.0, 0.40, -0.45, 0.0],
            [0.0, 0.0, 0.0, 0.0]
        ]

        self.segment = 0
        self.step = 0
        self.steps_per_segment = 30

        self.timer = self.create_timer(0.1, self.move)
        self.get_logger().info('Smooth movement started')

    def move(self):

        if self.segment >= len(self.waypoints) - 1:
            self.timer.cancel()
            self.get_logger().info('Movement completed')
            return

        start = self.waypoints[self.segment]
        end = self.waypoints[self.segment + 1]

        t = self.step / self.steps_per_segment

        msg = Float64MultiArray()
        msg.data = [
            a + (b - a) * t
            for a, b in zip(start, end)
        ]

        self.publisher.publish(msg)

        self.step += 1

        if self.step > self.steps_per_segment:
            self.segment += 1
            self.step = 0


def main(args=None):
    rclpy.init(args=args)
    node = KickDemo()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
