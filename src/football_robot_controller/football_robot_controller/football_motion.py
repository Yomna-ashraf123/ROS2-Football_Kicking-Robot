import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


def smooth(t):
    t = max(0.0, min(1.0, t))
    return 3.0*t*t - 2.0*t*t*t


class FootballMotion(Node):
    def __init__(self):
        super().__init__('football_motion_controller')

        self.left_pub = self.create_publisher(
            Float64MultiArray, '/left_leg_controller/commands', 10)
        self.right_pub = self.create_publisher(
            Float64MultiArray, '/right_leg_controller/commands', 10)

        self.declare_parameter('mode', 'walk')
        self.mode = self.get_parameter('mode').value.lower()

        self.timer = self.create_timer(0.05, self.update)
        self.start_time = self.get_clock().now()
        self.duration = 0.0

        # Joint order: hip_roll, hip_pitch, knee, ankle_roll
        self.neutral = [0.0, 0.0, 0.0, 0.0]

        # Small illustrative motion only; not a balance controller.
        self.walk_cycle = [
            ([0.0, 0.0, 0.0, 0.0],
             [0.0, 0.0, 0.0, 0.0]),
            ([0.0, 0.12, -0.20, 0.0],
             [0.0, -0.06, 0.10, 0.0]),
            ([0.0, 0.0, 0.0, 0.0],
             [0.0, 0.0, 0.0, 0.0]),
            ([0.0, -0.06, 0.10, 0.0],
             [0.0, 0.12, -0.20, 0.0]),
        ]

        self.kick_cycle = [
            ([0.0, 0.0, 0.0, 0.0],
             [0.0, 0.0, 0.0, 0.0]),
            ([0.0, 0.12, -0.20, 0.0],
             [0.0, 0.0, 0.0, 0.0]),
            ([0.0, 0.20, -0.35, 0.0],
             [0.0, 0.0, 0.0, 0.0]),
            ([0.0, 0.0, 0.0, 0.0],
             [0.0, 0.0, 0.0, 0.0]),
        ]

        self.sequence = self.walk_cycle if self.mode == 'walk' else self.kick_cycle
        self.segment_time = 1.5 if self.mode == 'walk' else 1.0

        self.get_logger().info(
            f'Mode: {self.mode}. Publishing coordinated leg trajectory.')

    def publish(self, left, right):
        lm = Float64MultiArray()
        rm = Float64MultiArray()
        lm.data = left
        rm.data = right
        self.left_pub.publish(lm)
        self.right_pub.publish(rm)

    def update(self):
        elapsed = (self.get_clock().now() - self.start_time).nanoseconds / 1e9

        if self.mode == 'walk':
            cycle_duration = len(self.sequence) * self.segment_time
            cycle_time = elapsed % cycle_duration
            index = int(cycle_time / self.segment_time)
            phase = (cycle_time % self.segment_time) / self.segment_time
        else:
            total = (len(self.sequence) - 1) * self.segment_time
            if elapsed >= total:
                self.publish(self.neutral, self.neutral)
                self.get_logger().info('Kick sequence completed.')
                self.timer.cancel()
                return
            index = min(int(elapsed / self.segment_time), len(self.sequence)-2)
            phase = (elapsed % self.segment_time) / self.segment_time

        left_a, right_a = self.sequence[index]
        left_b, right_b = self.sequence[(index + 1) % len(self.sequence)]
        s = smooth(phase)

        left = [a + s*(b-a) for a, b in zip(left_a, left_b)]
        right = [a + s*(b-a) for a, b in zip(right_a, right_b)]

        self.publish(left, right)


def main(args=None):
    rclpy.init(args=args)
    node = FootballMotion()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish([0.0]*4, [0.0]*4)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
