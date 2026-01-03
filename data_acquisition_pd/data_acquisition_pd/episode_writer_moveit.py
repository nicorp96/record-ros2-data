from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from datetime import datetime
import pickle
import os
import numpy as np
from pathlib import Path
import rclpy
from std_msgs.msg import Bool, Float32
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image, JointState
from geometry_msgs.msg import Point
import cv2 as cv
import yaml
import threading
from rclpy.node import Node

from diffusion_interfaces.msg import ObsAct


def write_frames_to_mp4(frames, mp4_path):
    height, width, _ = frames[0].shape
    fourcc = cv.VideoWriter_fourcc(*"avc1")
    out = cv.VideoWriter(str(mp4_path), fourcc, 10, (width, height))
    for frame in frames:
        # bgr_frame = cv.cvtColor(frame, cv.COLOR_)
        out.write(frame)
    out.release()

class EpisodeWritterMoveit(Node):
    def __init__(self, node_name,config_name, *, context = None, cli_args = None, namespace = None, use_global_arguments = True, enable_rosout = True, start_parameter_services = True, parameter_overrides = None, allow_undeclared_parameters = False, automatically_declare_parameters_from_overrides = False):
        super().__init__(node_name, context=context, cli_args=cli_args, namespace=namespace, use_global_arguments=use_global_arguments, enable_rosout=enable_rosout, start_parameter_services=start_parameter_services, parameter_overrides=parameter_overrides, allow_undeclared_parameters=allow_undeclared_parameters, automatically_declare_parameters_from_overrides=automatically_declare_parameters_from_overrides)
        current_dir = get_package_share_directory("data_acquisition_pd")
        self.config_file_path = os.path.join(current_dir, "config", config_name)
        self._logger = self.get_logger()
        self.__load_config_file__()
        # self.timer = self.create_timer(self.data_period_freq, self.save_observations)
        self.save_dir = Path(os.path.join(os.getcwd(), self.config["save_dir"]))
        self.episode_dir = self.save_dir / datetime.now().strftime("%Y%m%dT%H%M%S%f")
        assert not self.episode_dir.exists()

        self.subscribe_episode = self.create_subscription(
            Bool, self.config["episode_start_topic"], self.episode_start_callback, 10
        )
        self.subscribe_episode = self.create_subscription(
            Bool, self.config["episode_stop_topic"], self.episode_stop_callback, 10
        )
        self.subscribe_obs_actions = self.create_subscription(
            ObsAct, self.config["topic_action"], self.callback_action, 10
        )
        self.cv_bridge = CvBridge()
        self.timestamps = []
        self.observations = []
        self.actions = []
        self.trigger_episode = False

    def __load_config_file__(self):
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


    def __len__(self):
        return len(self.observations)

    def __declare_params__(self):
        super().__declare_params__()
        self.declare_parameter("data_period_freq", 0.1)

    def __load_params__(self):
        super().__load_params__()
        self.data_period_freq = self.get_parameter("data_period_freq").value


    @property
    def current_gripper(self):
        return self._current_gripper_pos
    
    @current_gripper.setter
    def current_gripper(self, pos):
        self._current_gripper_pos = pos

    def save_data(self):
        assert len(self) > 0

        # Create episode dir
        self.episode_dir.mkdir(parents=True)
        # Write images as MP4 videos
        for key in self.observations[0].keys():
            if "image" in key:
                frames = [obs[key] for obs in self.observations if key in obs]
                video_path = self.episode_dir / f"{key}.mp4"
                write_frames_to_mp4(frames, video_path)

        # Write rest of episode data
        with open(
            self.episode_dir / "data.pkl", "wb"
        ) as f:  # Note: Not secure. Only unpickle data you trust.
            pickle.dump(
                {
                    "timestamps": self.timestamps,
                    "observations": self.observations,
                    "actions": self.actions,
                },
                f,
            )
        num_episodes = len(
            [child for child in self.save_dir.iterdir() if child.is_dir()]
        )
        self._logger.info(f"Saved episode to {self.episode_dir} ({num_episodes} total)")
        self.reset()

    def reset(self):
        self.observations = []
        self.actions = []
        self.timestamps = []
        self.episode_dir = self.save_dir / datetime.now().strftime("%Y%m%dT%H%M%S%f")

    def convert_image_to_cv(self, topic_data: Image):
        try:
            # Convert to OpenCV image (NumPy array)
            cv_image = self.cv_bridge.imgmsg_to_cv2(topic_data, desired_encoding="bgr8")
            return cv_image
        except Exception as e:
            self._logger.error(f"Failed to convert image: {e}")
            return None

    @staticmethod
    def point_msg_to_numpy(point_msg: Point):
        return np.array([point_msg.x, point_msg.y, point_msg.z])
    
    @staticmethod
    def quaternion_msg_to_numpy(quat_msg):
        return np.array([quat_msg.x, quat_msg.y, quat_msg.z, quat_msg.w])

    def save_observations(self, obs_act: ObsAct):
        obs_dict = {}
        action_dict = {}
        observations = obs_act.obs
        action = obs_act.actions

        for image_obs in observations.images:
            image_np = self.convert_image_to_cv(image_obs.image)
            obs_dict.update({image_obs.key: image_np})
        
        if self.config["with_base"]:
            obs_dict.update({"base_pose": self.point_msg_to_numpy(observations.base_pose)})  # Pose of roboter base
            action_dict.update({"base_pose": self.point_msg_to_numpy(action.action_base_pos)})
        obs_dict.update({"gripper_pos": np.array([observations.gripper_pos],dtype=np.float32)})
        obs_dict.update({"arm_pos": self.point_msg_to_numpy(observations.arm_pos)})
        obs_dict.update({"arm_quat": self.quaternion_msg_to_numpy(observations.arm_quat)})
        self._logger.info(f"obs_dict: {obs_dict}")
        self.observations.append(obs_dict)

        action_dict.update({"gripper_pos": np.array([action.action_gripper_pos], dtype=np.float32)})
        action_dict.update({"arm_pos": self.point_msg_to_numpy(action.action_arm_pos)})
        action_dict.update({"arm_quat": self.quaternion_msg_to_numpy(action.action_arm_ori)})
        self.actions.append(action_dict)

    def callback_action(self, msg: ObsAct):
        if self.trigger_episode:
            self.save_observations(msg)
        else:
            self._logger.warn("The episode is not started")

    def episode_start_callback(self, msg):
        self.trigger_episode = msg.data

    # TODO: Another thread to save data
    def episode_stop_callback(self, msg):
        self.trigger_episode = msg.data
        if len(self) > 0:
            self._logger.info(f"Saving episode in: {self.episode_dir}")
            self.save_async()

    def save_async(self):
        print("Saving successful episode to disk...")
        # Note: Disk writes may cause latency spikes in low-level controllers
        self.flush_thread = threading.Thread(target=self.save_data, daemon=True)
        self.flush_thread.start()


# Main Function to Start the ROS 2 Node
def main():
    rclpy.init()
    config_file = "robert_config_writer.yaml"
    ros_node = EpisodeWritterMoveit(node_name="episode_writer", config_name=config_file)
    rclpy.spin(ros_node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
