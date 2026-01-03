from control_msgs.action import FollowJointTrajectory
from control_msgs.action import GripperCommand
from rclpy.action import ActionClient
from trajectory_msgs.msg import JointTrajectoryPoint
from moveit.planning import (
    MultiPipelinePlanRequestParameters,
    MoveItPy,
)  # must be included even if not directly used
from moveit.core.kinematic_constraints import (
    construct_joint_constraint,
)  # must be included even if not directly used
from moveit.core.robot_state import RobotState
import yaml
from rclpy.node import Node
from moveit_configs_utils import MoveItConfigsBuilder
from geometry_msgs.msg import PoseStamped
import time

def load_joint_names_from_yaml(yaml_file_path, logger=None):
    """Load joint names from the given YAML file."""
    try:
        with open(yaml_file_path, "r") as file:
            data = yaml.safe_load(file)
            joint_names = data.get("joints", [])
            return joint_names
    except Exception as e:
        if logger:
            logger.error(f"Failed to load joint names from YAML file: {e}")
        return []


class ArmCommander(Node):
    def __init__(self, config, parameter_overrides=None):
        super().__init__("arm_commander", parameter_overrides=parameter_overrides)
        self.logger = self.get_logger()
        self.config = config
        self.initialize_moveit()
        self.logger.error(self.config["trajectory_controller_topic"])
        self.trajectory_client = ActionClient(
            self,
            FollowJointTrajectory,
            self.config["trajectory_controller_topic"],
        )
        if self.config["arm"] == "kinova_sim":
            self.gripper_client = ActionClient(
                self,
                FollowJointTrajectory,
                self.config["gripper_controller_name"],
            )
        else:
            self.gripper_client = ActionClient(
                self,
                GripperCommand,
                self.config["gripper_controller_name"],
            )
        # Wait until the action server is ready
        self.logger.info("Waiting for gripper action server...")
        self.gripper_client.wait_for_server()
        self.logger.info("Gripper action server is ready.")

        # Wait for the controller to be ready
        self.logger.info("Waiting for trajectory action server...")
        self.trajectory_client.wait_for_server()
        self.logger.info("Trajectory action server is ready.")

    def initialize_moveit(self):
        self.logger.info("Initializing MoveItPy...")
        self.moveit = MoveItPy(node_name="moveitpy")
        self.planning_scene_monitor = self.moveit.get_planning_scene_monitor()
        self.robot_model = self.moveit.get_robot_model()
        self.arm = self.moveit.get_planning_component(self.config["planning_group_arm"])
        self.arm.set_workspace(
            min_x=-1.0, min_y=-1.0, min_z=0.0, max_x=1.0, max_y=1.0, max_z=2.0
        )
        self.logger.info("MoveItPy initialized.")

    def plan_and_execute(self):
        plan_result = self.arm.plan()
        if plan_result:
            self.logger.info("Executing plan")
            robot_trajectory = plan_result.trajectory
            self.moveit.execute(robot_trajectory, controllers=[])
        else:
            self.logger.error("Planning failed")        
        
    def get_current_state(self):
        with self.planning_scene_monitor.read_only() as scene:
            robot_state = scene.current_state
        return robot_state
        

        
    def send_gripper_command(self, action):
        """Send command to gripper action controller"""
        if self.config["robot_name"] == "kinova_sim":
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
            point.positions = [
                action[0],  # Open or close position
                0.5236,
                action[0],
                0.5236,
                action[0],
                0.5236,
            ]  # List of 6 floats
            self._logger.info("Sending OPEN gripper command")
            # Optionally set time duration
            point.time_from_start.sec = 1
            point.time_from_start.nanosec = 0

            # Add the point to trajectory
            goal_msg.trajectory.points.append(point)
        else:
            goal_msg = GripperCommand.Goal()
            goal_msg.command.position = float(
            min(
                    max(float(action[0]), self.config["min_gripper_pos"]),
                    self.config["max_gripper_pos"]
                )
            )
        # Send goal asynchronously
        self.gripper_client.send_goal_async(goal_msg)


    def send_joint_trajectory(
        self, target_positions, target_velocities=None, duration=1.0
    ):
        """Send a trajectory command using the action client."""
        if not self.trajectory_client.wait_for_server(timeout_sec=5.0):
            self.logger.error("Trajectory action server not available!")
            return

        # Create trajectory goal
        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory.joint_names = self.config["joints"]

        # Create a trajectory point
        point = JointTrajectoryPoint()
        point.positions = target_positions  # Target positions for each joint
        if target_velocities:
            point.velocities = target_velocities  # Set velocities if provided
        point.time_from_start.sec = int(duration)
        point.time_from_start.nanosec = int((duration - int(duration)) * 1e9)

        goal_msg.trajectory.points.append(point)
        self.trajectory_client.send_goal_async(goal_msg)

    def send_arm_cmd(self, action_seq):
        try:
            for i, action in enumerate(action_seq):
                #self.logger.info(f"Sending arm command: {action_seq[i]}")
                # Create Pose from action
                pose_goal = PoseStamped()                             # define a pose of the end effector
                pose_goal.header.frame_id = "base_link"
                pose_goal.pose.position.x = float(action["arm_pos"][0])
                pose_goal.pose.position.y = float(action["arm_pos"][1])
                pose_goal.pose.position.z = float(action["arm_pos"][2])
                pose_goal.pose.orientation.x = float(action["arm_quat"][0])
                pose_goal.pose.orientation.y = float(action["arm_quat"][1])
                pose_goal.pose.orientation.z = float(action["arm_quat"][2])
                pose_goal.pose.orientation.w = float(action["arm_quat"][3])
                robot_model = self.moveit.get_robot_model()
                robot_state = RobotState(robot_model) # NEVER reuse robot_states
                # Extract the Pose from the PoseStamped
                pose = pose_goal.pose
                # Use IK
                success = robot_state.set_from_ik(
                    self.config["planning_group_arm"],  # planning group name (e.g., "arm")
                    pose,
                    self.config["tool_name"],  # tip link name (e.g., "ee_link" or "arm_end_effector")
                    timeout=0.1,
                )
                robot_state.update()

                if not success:
                    self.logger.error("IK solution not found.")
                    return None
                # Send to the controller
                all_joint_positions = robot_state.joint_positions

                # Get the ordered joint names from your controller config
                joint_names = self.config["joints"]

                # Extract positions in order
                ordered_positions = [all_joint_positions[name] for name in joint_names]

                #self.logger.info(f"robot_state.joint_positions: {ordered_positions}")
                self.send_joint_trajectory(
                    target_positions=ordered_positions,
                    duration=self.config["delta_t"]
                )
                self.send_gripper_command(action_seq[i]["gripper_pos"])
                time.sleep(self.config["delta_t"])

        except Exception as e:
            self.logger.error(f"Error sending arm command: {e}")

    