import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import Image, JointState
from tf2_ros import TransformListener, Buffer
import numpy as np
import rclpy
from diffusion_interfaces.msg import Observations, ImageObs
from data_acquisition_pd.utils.base_node import BaseNode
from geometry_msgs.msg import Point, Quaternion
import time

class RobotStateLA(BaseNode):
    def __init__(self, parameter_overrides=None):
        super().__init__("robot_state_node", parameter_overrides=parameter_overrides)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cv_bridge = CvBridge()

    def convert_image_to_cv(self, topic_data: Image, topic_key: str):
        try:
            # Convert to OpenCV image (NumPy array)
            cv_image = self.cv_bridge.imgmsg_to_cv2(topic_data, desired_encoding="bgr8")
            # resize image
            img_resized = cv2.resize(
                cv_image,
                (
                    self.config[topic_key]["shape"][0],
                    self.config[topic_key]["shape"][1],
                ),
            )
            return img_resized
        except Exception as e:
            self._logger.error(f"Failed to convert image: {e}")
            return None

    def get_current_pose(self, frame_source, frame_target):
        # In your function:
        try:
            #now = rclpy.time.Time()  # Use the current time or a specific time
            trans: TransformStamped = self.tf_buffer.lookup_transform(
                frame_source,
                frame_target,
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
        
    def get_current_gripper_pos(self):
        current_gripper_pos = None
        for topic_key, topic_data in self._dict_store_data.items():
            if isinstance(topic_data, JointState):
                joint_positions_dict = dict(zip(topic_data.name, topic_data.position))
                current_gripper_pos = np.array([joint_positions_dict[
                    self.config["gripper_joint_name"]
                ]])
        if current_gripper_pos is None:
            self._logger.error("Failed to get gripper position.")
        return current_gripper_pos

    def get_current_observations(self) -> dict:
        obs_dict = {}
        current_gripper_pos = None
        current_base_pos, current_base_ori = None, None
        for topic_key, topic_data in self._dict_store_data.items():
            if isinstance(topic_data, Image):
                image_np = self.convert_image_to_cv(topic_data, topic_key)
                obs_dict.update({topic_key: image_np})
            if isinstance(topic_data, JointState):
                joint_positions_dict = dict(zip(topic_data.name, topic_data.position))
                current_gripper_pos = np.array([joint_positions_dict[
                    self.config["gripper_joint_name"]
                ]])

        current_tcp_pos, current_tcp_ori = self.get_current_pose(
            self.config["frame_base_arm"], self.config["frame_tcp_arm"]
        )

        if "frame_base_robot" in self.config.keys():
            current_base_pos, current_base_ori = self.get_current_pose(
                self.config["frame_base_robot"], self.config["frame_tcp_arm"]
            )
            obs_dict["base_pose"] = current_base_pos
        if current_tcp_pos is None or current_gripper_pos is None:
            self._logger.error("Failed to get observations.")
            self._logger.error(f"TCP or base position is {current_base_pos}.")
            self._logger.error(f"TCP or base orientation is {current_tcp_ori}.")
            self._logger.error(f"Gripper position is {current_gripper_pos}.")
            return {}
        obs_dict["arm_pos"] = current_tcp_pos
        obs_dict["arm_quat"] = current_tcp_ori
        obs_dict["gripper_pos"] = current_gripper_pos
        return obs_dict
        
    def get_current_obs_topic(self) -> Observations:
        obs_msg = Observations()
        current_gripper_pos = None
        
        for topic_key, topic_data in self._dict_store_data.items():
            if isinstance(topic_data, Image):
                #image_np = self.convert_image_to_cv(topic_data, topic_key)
                img_obs = ImageObs()
                img_obs.key = topic_key
                img_obs.image = topic_data
                obs_msg.images.append(img_obs)
            if isinstance(topic_data, JointState):
                joint_positions_dict = dict(zip(topic_data.name, topic_data.position))
                current_gripper_pos = np.array([joint_positions_dict[
                    self.config["gripper_joint_name"]
                ]])

        current_tcp_pos, current_tcp_ori = self.get_current_pose(
            self.config["frame_base_arm"], self.config["frame_tcp_arm"]
        )

        if "frame_base_robot" in self.config.keys():
            current_base_pos, _ = self.get_current_pose(
                self.config["frame_base_robot"], self.config["frame_tcp_arm"]
            )
            obs_msg.base_pose = Point(x=current_base_pos[0], y=current_base_pos[1], z=current_base_pos[2])
        else:
            obs_msg.base_pose = Point()
        if current_tcp_pos is None or current_base_pos is None or current_gripper_pos is None:
            self._logger.error("Failed to get observations.")
            return None
        
        obs_msg.arm_pos = Point(x=current_tcp_pos[0], y=current_tcp_pos[1], z=current_tcp_pos[2])
        obs_msg.arm_quat = Quaternion(x=current_tcp_ori[0], y=current_tcp_ori[1], z=current_tcp_ori[2], w=current_tcp_ori[3])
        obs_msg.gripper_pos = float(x=current_base_pos[0])
        return obs_msg
        