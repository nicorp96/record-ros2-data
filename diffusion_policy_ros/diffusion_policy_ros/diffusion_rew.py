import os
import queue
import rclpy
from rclpy.node import Node
import yaml
import threading
import time
from data_acquisition_pd.utils.robot_state import RobotStateLA
from data_acquisition_pd.utils.base_commander import BaseCommander
from data_acquisition_pd.utils.arm_cmd_moveit import ArmCommander
from diffusion_policy_research.models.diffusion_policy_eval import DiffusionPolicyEval

class DiffusionPolicyROS(Node):
    def __init__(self, config_path, robot_state: RobotStateLA, parameter_overrides=None,):
        super().__init__("diffusion_policy_node", parameter_overrides=parameter_overrides)
        self._logger = self.get_logger()
        self.config_file_path = config_path
        self.config: dict = None
        self.load_config_file()
        self.robot_state = robot_state
        self.timer_obs = self.create_timer(self.config["timer_s"], self.timer_callback)
        self._observations_queue = queue.Queue(maxsize=self.config["obs_queue_size"])
        self._actions_queue = queue.Queue(maxsize=self.config["act_queue_size"])
        path = os.path.join(os.getcwd(), self.config["model_ckp_path"])
        save_run_dir = (
            "/home/nicolasrodriguez/Documents/DiffPolicyResearch-master/runs/"
            + time.strftime("%Y%m%d-%H%M%S")
        )
        self.diffusion_policy = DiffusionPolicyEval(path, save_run_dir)
        self.base_cmd = None
        if "base_cmd_topic" in self.config.keys():
            self.base_cmd = BaseCommander(
                self,
                name="base_commander",
                config=self.config, robot_state=self.robot_state)
        self.arm_cmd = ArmCommander(
            config=self.config,
            parameter_overrides=parameter_overrides)
        self._thread_actions = threading.Thread(target=self.actions_command, args=(),daemon=True)
        self._thread_actions.start()

    def load_config_file(self):
        self.declare_parameter("config_policy_path", "/config/config_file.yaml")
        #self.config_file_path = self.get_parameter("config_policy_path").value
        try:
            with open(self.config_file_path, "r") as file:
                self.config = yaml.safe_load(file)
                self._logger.info(f"Loaded config file: {self.config_file_path}")
        except FileNotFoundError:
            self._logger.error(f"Error: File '{self.config_file_path}' not found.")
        except yaml.YAMLError as e:
            self._logger.error(f"Error parsing YAML file: {e}")
        except Exception as e:
            self._logger.error(f"Unexpected error: {e}")
        

    def timer_callback(self):
        #TODO: Check if Queue is neccesary
        #TODO: Check if obs is None not working, stils obs with None values
        obs: dict() = self.robot_state.get_current_observations()

        if len(obs) > 0:
            self._observations_queue.put(obs)
        else:
            self._logger.error("Failed to get observation.")

        if self._observations_queue.qsize() > self.config["obs_horizon"]:
            obs_list = [self._observations_queue.get() for i in range(self.config["obs_horizon"])]
            self.policy_inference(obs_list)

    def policy_inference(self, obs_list):
        # Placeholder for policy inference logic
        # This should be replaced with actual inference code
        try:
            # self._logger.info(f"Policy inference with observations: {len(obs_list)}")
            # self._logger.info(f"Observation shapes: {[values.shape for key, values in obs_list[0].items()]}")
            
            #TODO: Policy inference not working yet error:
            action_seq = self.diffusion_policy.step(obs_list)
            self._actions_queue.put(action_seq)
            # self._logger.info(f"Policy inference: {action_seq}")
        except Exception as e:
            self._logger.error(f"Policy inference error: {e}")
            bse_image_shape = obs_list[0]["base_image"].shape
            wrist_image_shape = obs_list[0]["wrist_image"].shape
            arm_pos_shape = obs_list[0]["arm_pos"].shape
            arm_quat_shape = obs_list[0]["arm_quat"].shape
            gripper_pos_shape = obs_list[0]["gripper_pos"].shape
            self._logger.error(f"Policy inference shapes: {bse_image_shape}, {wrist_image_shape}, {arm_pos_shape}, {arm_quat_shape}, {gripper_pos_shape}")

    
    def actions_command(self):
        while rclpy.ok():
            if self._actions_queue.qsize() > 0:
                try:
                    action_seq = self._actions_queue.get()
                    # base command
                    if self.base_cmd is not None:
                        self.base_cmd.send_base_cmd(action_seq)
                    self.arm_cmd.send_arm_cmd(action_seq)
                except Exception as e:
                    self._logger.error(f"Actions command error: {e}")


def main():
    rclpy.init()
    #path_config = "/home/nicolasrodriguez/research-dual-robot/src/ros-recorder/diffusion_policy_ros/config/ur5_iq_sim_state_config.yaml"
    path_config = "/home/nrodriguez/workspaces/robert_ws/src/ros-recorder/diffusion_policy_ros/config/robert_sim_state_config.yaml"
    node_robot_state = RobotStateLA(path_config)
    #path = "/home/nicolasrodriguez/research-dual-robot/src/ros-recorder/diffusion_policy_ros/config/ur5_iq_diffusion_policy.yaml"
    path = "/home/nrodriguez/workspaces/robert_ws/src/ros-recorder/diffusion_policy_ros/config/robert_diffusion_policy.yaml"
    node_diffusion_policy = DiffusionPolicyROS(config_path=path,robot_state=node_robot_state)
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node_robot_state)
    executor.add_node(node_diffusion_policy)
    try:
        executor.spin()
    except Exception as e:
        node_robot_state.get_logger().error(f"Error occurred: {e}")
    finally:
        node_robot_state.destroy_node()
        node_diffusion_policy.destroy_node()
        executor.shutdown()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
