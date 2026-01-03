import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from geometry_msgs.msg import TwistStamped


class JoyToTwist(Node):
    def __init__(self):
        super().__init__("joy_to_twist")

        # Subscribe to joystick messages
        self.subscription = self.create_subscription(Joy, "/joy", self.joy_callback, 10)

        # Publish Cartesian velocity commands
        self.publisher = self.create_publisher(TwistStamped, "/delta_twist_cmds", 10)

        self.timer_period = 0.01  # Publish rate (in seconds) -> 100Hz
        self.timer = self.create_timer(self.timer_period, self.publish_twist)
        self.latest_joy = None

        # Scale factors for joystick input
        self.linear_scale = 0.5  # Adjust speed for linear movement
        self.angular_scale = 0.3  # Adjust speed for rotation

    def joy_callback(self, msg):
        """Callback function to process joystick input and convert to TwistStamped"""
        self.latest_joy = msg  # Store latest joystick input

        # # Publish TwistStamped message
        # self.publisher.publish(twist)

    def publish_twist(self):
        if self.latest_joy:
            twist_msg = TwistStamped()
            twist_msg.header.stamp = self.get_clock().now().to_msg()
            twist_msg.twist.linear.x = self.latest_joy.axes[1] * 0.5  # Adjust scale
            twist_msg.twist.angular.z = self.latest_joy.axes[0] * 0.5
            self.publisher.publish(twist_msg)


def main():
    rclpy.init()
    node = JoyToTwist()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
