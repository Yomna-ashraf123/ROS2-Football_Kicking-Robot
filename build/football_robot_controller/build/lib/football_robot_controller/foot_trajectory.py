import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


class FootTrajectory(Node):

    def __init__(self):
        super().__init__('foot_trajectory')

        self.publisher = self.create_publisher(
            Float64MultiArray,
            '/foot_target',
            10
        )

        # Foot positions relative to the hip, in meters [x, z]
        self.points = [
            [0.020, -0.170],  # Starting position
            [0.025, -0.165],  # Begin lifting
            [0.035, -0.158],  # Lift more
            [0.045, -0.162],  # Move forward
            [0.050, -0.170],  # Forward position
            [0.035, -0.168],  # Return
            [0.020, -0.170]   # Starting position
        ]

        self.index = 0
        self.timer = self.create_timer(1.1, self.send_next)

        self.get_logger().info('Foot trajectory started')

    def send_next(self):

        if self.index >= len(self.points):
            self.timer.cancel()
            self.get_logger().info('Trajectory completed')
            return

        msg = Float64MultiArray()
        msg.data = self.points[self.index]

        self.publisher.publish(msg)

        self.get_logger().info(
            f'Point {self.index + 1}: {msg.data}'
        )

        self.index += 1


def main(args=None):
    rclpy.init(args=args)
    node = FootTrajectory()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

