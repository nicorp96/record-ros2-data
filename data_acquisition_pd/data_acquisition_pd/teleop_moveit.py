import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy, JointState, Image
from tf2_ros import TransformListener, Buffer
from geometry_msgs.msg import TransformStamped, TwistStamped
import moveit.planning
from moveit.planning import (
    MultiPipelinePlanRequestParameters,
    MoveItPy,
)  # must be included even if not directly used

from moveit.core.kinematic_constraints import (
    construct_joint_constraint,
)  # must be included even if not directly used
from moveit.core.robot_state import RobotState

import queue
from geometry_msgs.msg import Point
import numpy as np
from scipy.spatial.transform import Rotation as R
import threading
import time
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from control_msgs.action import GripperCommand
import yaml
from diffusion_interfaces.msg import ObsAct, Actions, Observations, ImageObs


def load_yaml(yaml_file_path, logger=None):
    """Load joint names from the given YAML file."""
    try:
        with open(yaml_file_path, "r") as file:
            data = yaml.safe_load(file)
            return data
    except Exception as e:
        if logger:
            logger.error(f"Failed to load YAML file: {e}")
        return []


class TeleoperationMoveit(Node):
    def __init__(self):
        super().__init__("teleop")
        self._load_params()
        self.config = load_yaml(self.config_file)
        self.moveit = MoveItPy(node_name="moveit_teleop")
        self.planning_scene_monitor = self.moveit.get_planning_scene_monitor()
        self.robot_model = self.moveit.get_robot_model()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.arm = self.moveit.get_planning_component(self.config["arm_group_name"])
        self.arm.set_workspace(
            min_x=-1.0, min_y=-1.0, min_z=0.0, max_x=1.0, max_y=1.0, max_z=2.0
        )
        # Load URDF and create KDL chain
        self._logger = self.get_logger()
        self.lambda_damping = 0.01
        self.trajectory_client = ActionClient(
            self,
            FollowJointTrajectory,
            "/" + self.config["trajectory_controller_name"] + "/follow_joint_trajectory",
        )
        if self.config["robot"] == "kinova_sim":
            self.gripper_client = ActionClient(
                self,
                FollowJointTrajectory,
                "/" + self.config["gripper_controller_name"] + "/follow_joint_trajectory",
            )
        elif self.config["robot"] == "xarm":
            self.gripper_client = ActionClient(
                self,
                GripperCommand,
                "/" + self.config["gripper_controller_name"] + "/gripper_action",
            )
        else:
            self.gripper_client = ActionClient(
                self,
                GripperCommand,
                "/" + self.config["gripper_controller_name"] + "/gripper_cmd",
            )

        # Wait until the action server is ready
        self._logger.info("Waiting for gripper action server...")
        self.gripper_client.wait_for_server()
        self._logger.info("Gripper action server is ready.")

        # Wait for the controller to be ready
        self._logger.info("Waiting for trajectory action server...")
        self.trajectory_client.wait_for_server()
        self._logger.info("Trajectory action server is ready.")

        self._create_subscribers()

        self._create_publishers()

        # Queue for joystick commands
        self.latest_joy_queue = queue.Queue()
        self.prev_joy = None
        self.image_1 = ImageObs()
        self.image_2 = ImageObs()
        self.old_obs = None
        # Scale factors for motion
        self.linear_scale = self.config["linear_vel_scale"]
        self.angular_scale = self.config["angular_vel_scale"]
        self.worker_thread = threading.Thread(
            target=self.process_joy_commands, daemon=True
        )
        self.worker_thread.start()
    
    def _create_subscribers(self):
        # Subscriptions
        self.subscription_joy = self.create_subscription(
            Joy, "/joy", self.joy_callback, 10
        )
        self.subscrition_cam1 = self.create_subscription(Image, "/cam1/image", self.image_callback_cam_1, 10)
        self.subscrition_cam2 = self.create_subscription(Image, "/cam2/image", self.image_callback_cam_2, 10)

    def image_callback_cam_1(self, msg):
        """Callback for camera image input."""
        self.image_1 = ImageObs()
        self.image_1.image = msg
        self.image_1.key = "base_image"

    def image_callback_cam_2(self, msg):
        """Callback for camera image input."""
        self.image_2 = ImageObs()
        self.image_2.image = msg
        self.image_2.key = "wrist_image"

    def _create_publishers(self):
        self.joint_trajectory_pub = self.create_publisher(
            JointTrajectory,
            "/joint_trajectory_controller/joint_trajectory",
            10, 
        )
        self.obs_action_pub = self.create_publisher(
            ObsAct,
            "/teleop_d/obs_action",
            10,
        )
        if self.config["is_base"]:
            self.cmd_vel_pub = self.create_publisher(TwistStamped, '/diff_drive_base_controller/cmd_vel', 10)

    def _load_params(self):
        self.declare_parameter("config_file", "")  # Joint names file parameter
        self.config_file = self.get_parameter("config_file").value

    def get_current_base_pose(self):
        try:
            #now = rclpy.time.Time()  # Use the current time or a specific time
            trans: TransformStamped = self.tf_buffer.lookup_transform(
                self.config["ref_base_frame"],
                self.config["base_frame"],
                rclpy.time.Time(),  # or world frame  # your TCP frame
            )
            current_pos = np.array(
                [
                    trans.transform.translation.x,
                    trans.transform.translation.y,
                    trans.transform.translation.z,
                ]
            )
            # Get current orientation as quaternion
            current_ori = np.array(
                [
                    trans.transform.rotation.x,
                    trans.transform.rotation.y,
                    trans.transform.rotation.z,
                    trans.transform.rotation.w,
                ]
            )
            return current_pos, current_ori
        except Exception as e:
            self._logger.error(f"TF lookup failed: {e}")
            return None, None

    def joy_callback(self, msg):
        """Callback for joystick input."""
        joy_changed = False
        
        if self.prev_joy:
            pressed_buttons = [0, 1, 2, 3, 9, 10, 11, 12, 13, 14]
            joy_changed = any(
                msg.buttons[i] == 1 and self.prev_joy.buttons[i] == 0
                for i in pressed_buttons
            )
            # Scale adjustment with button press detection (debouncing)
            if (
                msg.buttons[8] == 1 and self.prev_joy.buttons[8] == 0
            ):  # Button 8 (Decrease)
                self.linear_scale = max(
                    0.001, self.linear_scale - 0.01
                )  # Prevent negative scale
                self._logger.info(f"Decreased linear scale: {self.linear_scale}")

            if (
                msg.buttons[6] == 1 and self.prev_joy.buttons[6] == 0
            ):  # Button 9 (Increase)
                self.linear_scale = min(
                    0.1, self.linear_scale + 0.01
                )  # Limit max scale
                self._logger.info(f"Increased linear scale: {self.linear_scale}")

            if msg.buttons[10] == 1 and self.prev_joy.buttons[10] == 0:
                self.send_gripper_command(open_gripper=True)

            if msg.buttons[9] == 1 and self.prev_joy.buttons[9] == 0:
                self.send_gripper_command(open_gripper=False)

        if joy_changed:
            #self._logger.info("Joystick input changed, adding to queue")
            self.latest_joy_queue.put(msg)  # Add changed message to queue
        self.prev_joy = msg  # Store the current message as previous for next comparison

        if self.config["is_base"]:
            if (abs(msg.axes[0]) > 0.01 or abs(msg.axes[1]) > 0.01 or abs(msg.axes[2]) > 0.01):
                self.send_base_vel_cmd(msg)
                time.sleep(0.2)
                action = self.get_action()
                # Publish twist actions
                if self.old_obs is not None:
                    self.publish_obs_action(self.old_obs, action)
                self.old_obs = self.get_current_obs_topic()
        
    def send_base_vel_cmd(self, msg):
        twist_msg = TwistStamped()
        twist_msg.header.stamp = self.get_clock().now().to_msg()
        twist_msg.header.frame_id = 'base_link'

        twist_msg.twist.linear.x = msg.axes[1] * 0.1  # forward/backward
        twist_msg.twist.linear.y = msg.axes[0] * 0.1  # strafing
        twist_msg.twist.linear.z = 0.0

        twist_msg.twist.angular.x = 0.0
        twist_msg.twist.angular.y = 0.0
        twist_msg.twist.angular.z = msg.axes[2] * 0.1  # e.g., rotation

        self.cmd_vel_pub.publish(twist_msg)

    def send_gripper_command(self, open_gripper=True):
        """Send command to gripper action controller"""
        if self.config["robot"] == "kinova_sim":
            ## Create goal message
            goal_msg = FollowJointTrajectory.Goal()

            # Set the joint names
            goal_msg.trajectory.joint_names = [
                "arm_joint_finger_1",
                "arm_joint_finger_tip_1",
                "arm_joint_finger_2",
                "arm_joint_finger_tip_2",
                "arm_joint_finger_3",
                "arm_joint_finger_tip_3",
            ]

            # Create a single trajectory point
            point = JointTrajectoryPoint()

            # Set the positions for open or closed gripper
            if open_gripper:
                point.positions = [
                    0.8029,
                    0.5236,
                    0.8029,
                    0.5236,
                    0.8029,
                    0.5236,
                ]  # List of 6 floats
                self._logger.info("Sending OPEN gripper command")
            else:
                point.positions = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]  # List of 6 floats
                self._logger.info("Sending CLOSE gripper command")

            # Optionally set time duration
            point.time_from_start.sec = 1
            point.time_from_start.nanosec = 0

            # Add the point to trajectory
            goal_msg.trajectory.points.append(point)
        else:
            goal_msg = GripperCommand.Goal()
            if open_gripper:
                goal_msg.command.position = self.config[
                    "max_gripper_pos"
                ]  # Adjust based on max opening
                self._logger.info("Sending OPEN gripper command")
            else:
                goal_msg.command.position = self.config[
                    "min_gripper_pos"
                ]  # Fully closed
                self._logger.info("Sending CLOSE gripper command")

        # Send goal asynchronously
        self.gripper_client.send_goal_async(goal_msg)
        # TODO: Publish gripper action


    def send_joint_trajectory(
        self, target_positions, target_velocities=None, duration=1.0
    ):
        """Send a trajectory command using the action client."""
        if not self.trajectory_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("Trajectory action server not available!")
            return
        
        joint_model_group = self.moveit.get_robot_model().get_joint_model_group(self.config["arm_group_name"])
        # Create trajectory goal
        goal_msg = FollowJointTrajectory.Goal()
        
        goal_msg.trajectory.joint_names = joint_model_group.active_joint_model_names

        # Create a trajectory point
        point = JointTrajectoryPoint()
        point.positions = target_positions  # Target positions for each joint
        if target_velocities:
            point.velocities = target_velocities  # Set velocities if provided
        point.time_from_start.sec = int(duration)
        point.time_from_start.nanosec = int((duration - int(duration)) * 1e9)

        goal_msg.trajectory.points.append(point)
        self.trajectory_client.send_goal_async(goal_msg)
    
    def get_current_state(self):
        with self.planning_scene_monitor.read_only() as scene:
            robot_state = scene.current_state
        return robot_state

    def get_action(self):
        acton_msg = Actions()
        current_pose = self.get_current_state().get_pose(
                    link_name=self.config["tool_frame"])
        action_base_pos = Point()
        if self.config["is_base"]:
            base_pos, base_ori = self.get_current_base_pose()
            action_base_pos.x = base_pos[0]
            action_base_pos.y = base_pos[1]
            action_base_pos.z = base_pos[2]

        acton_msg.action_base_pos = action_base_pos
        acton_msg.action_arm_pos = current_pose.position
        acton_msg.action_arm_ori = current_pose.orientation
        acton_msg.action_gripper_pos = self.get_gripper_pos()
        return acton_msg
    
    def publish_obs_action(self, obs, action):
        obs_act_msg = ObsAct()
        obs_act_msg.obs = obs
        obs_act_msg.actions = action
        self.obs_action_pub.publish(obs_act_msg)

    def get_gripper_pos(self):
        current_griper_joint_pos = self.get_current_state().get_joint_group_positions(self.config["gripper_group_name"])
        # Get the gripper joint names
        gripper_joint_names = self.moveit.get_robot_model().get_joint_model_group(self.config["gripper_group_name"]).active_joint_model_names
        self._logger.info(f"Gripper joint names: {gripper_joint_names}")
        # Get only the position of one joint
        gripper_joint_name = self.config["gripper_joint_name"]
        gripper_joint_index = gripper_joint_names.index(gripper_joint_name)
        gripper_pos = current_griper_joint_pos[gripper_joint_index]
        gripper_state = float(gripper_pos)
        self._logger.info(f"Current gripper state: {gripper_state}")
        return gripper_state

    def get_current_obs_topic(self) -> Observations:
        obs_msg = Observations()
        current_robot_state =self.get_current_state()
        base_pose = Point()
        if self.config["is_base"]:
            base_pos_c, base_ori = self.get_current_base_pose()
            roll, pitch, yaw = R.from_quat(base_ori).as_euler('xyz', degrees=False)
            base_pose.x = base_pos_c[0]
            base_pose.y = base_pos_c[1]
            base_pose.z = yaw

        current_pose = self.get_current_state().get_pose(link_name=self.config["tool_frame"])
        obs_msg.arm_pos = current_pose.position
        obs_msg.arm_quat = current_pose.orientation
        obs_msg.gripper_pos = self.get_gripper_pos()
        obs_msg.images = [self.image_1, self.image_2]
        
        joint_positions = current_robot_state.get_joint_group_positions(self.config["arm_group_name"])
        joint_names = self.moveit.get_robot_model().get_joint_model_group(self.config["arm_group_name"]).active_joint_model_names
        joint_state_msg = JointState()
        joint_state_msg.name = joint_names
        joint_state_msg.position = [float(value) for value in joint_positions]

        obs_msg.joint_states = joint_state_msg
        obs_msg.base_pose = base_pose
        return obs_msg

    def get_jacobian(self):
        group_name = self.config["arm_group_name"]
        current_robot_state = self.get_current_state()
        jacobian = current_robot_state.get_jacobian(joint_model_group_name=group_name, reference_point_position=np.array([0,0,0]))
        return jacobian

    def process_joy_commands(self):
        """Processes joystick input and sends velocity commands using the Jacobian."""
        while rclpy.ok():
            try:
                joy_msg = self.latest_joy_queue.get(timeout=0.1)
                obs = self.get_current_obs_topic()
                current_joint_pos = self.get_current_state().get_joint_group_positions(self.config["arm_group_name"])
                jacobian = self.get_jacobian()
                delta_pos = np.array([
                    (np.float16(joy_msg.buttons[14])- np.float16(joy_msg.buttons[13]))* self.linear_scale,
                    (np.float16(joy_msg.buttons[11]) - np.float16(joy_msg.buttons[12]))* self.linear_scale,
                    (np.float16(joy_msg.buttons[3]) - np.float16(joy_msg.buttons[0])) * self.linear_scale,
                    0,
                    0,
                    (np.float16(joy_msg.buttons[1]) - np.float16(joy_msg.buttons[2])) * self.angular_scale,
                ])

                JT = jacobian.T
                J_damped_inv = JT @ np.linalg.inv(jacobian @ JT + self.lambda_damping**2 * np.eye(6))
                delta_q = J_damped_inv @ delta_pos
                new_joint_positions = current_joint_pos + delta_q
                self.send_joint_trajectory(
                    target_positions=new_joint_positions.tolist(),
                    #target_velocities=joint_velocities.tolist(),
                    duration=0.1,  # Adjust duration as needed
                )
                time.sleep(0.2)
                action = self.get_action()
                # # Publish twist actions
                self.publish_obs_action(obs, action)
            except queue.Empty:
                pass


def main():
    rclpy.init()
    node = TeleoperationMoveit()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
