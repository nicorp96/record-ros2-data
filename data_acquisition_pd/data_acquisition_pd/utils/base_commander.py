import numpy as np
import time
from rclpy.node import Node
from geometry_msgs.msg import Twist

class BaseCommander():
    """
    Base class for commanders.
    """

    def __init__(self, node:Node, name: str, config, robot_state):
        self.name = name
        self.config = config
        self.node = node
        self.robot_state = robot_state
        self.logger = self.node.get_logger()
        self.base_client = self.node.create_publisher(
            Twist,
            self.config["base_cmd_topic"],
            10,
        )
        self.dt = 0.2

    def send_base_cmd(self, action_seq):
        """
        Send base command to the robot.
        """
        try:
            for i in range(len(action_seq)):
                current_pos, current_ori = self.robot_state.get_current_base_pose()
                base_pose = action_seq[i]["base_pose"]
                twist = Twist()
                twist.linear.x = float(base_pose[0])* self.dt# - float(current_pos[0]) * self.dt
                twist.linear.y = float(base_pose[1])* self.dt# - float(current_pos[1]) * self.dt
                twist.linear.z = float(base_pose[2])* self.dt#- float(current_pos[2]) * self.dt
                self.base_client.publish(twist)
        except Exception as e: 
            self.logger.error(f"Error sending base command: {e}")