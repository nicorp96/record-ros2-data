# ROS Recorder 🚀🤖

## Overview

**ROS Recorder** is a modular ROS 2 repository for flexible data acquisition and policy deployment in robot learning and teleoperation.  
It provides custom nodes for recording demonstrations (using a PlayStation controller 🎮 or other teleop devices), episode writing, and running learned policies.  
Supports multiple robots, structured episode writing, teleoperation, and a GUI for easy operation.

---

## Features ✨

- 📦 **Custom data acquisition node** (not rosbag)
- 🤖 **Multi-robot support** (UR5, xArm, Franka, Kinova, Robert)
- 📝 **Episode writer** for structured demonstration recording
- 🎮 **Teleoperation launch files** for simulation and real robots (PS controller supported)
- 🖥️ **GUI** for user-friendly control
- 🗂️ **Custom output directory** with timestamped folders

---

## Installation 🛠️

Ensure you have ROS 2 (tested with Humble) installed. Clone and build the package in your workspace:

```bash
cd ~/ros2_ws/src
git clone https://gitlab.lrz.de/lasim/ros-recorder.git
cd ~/ros2_ws
colcon build
source install/setup.bash
```

---

## Usage 🚦


### Episode Writer

Record episodes with xArm:

```bash
ros2 run data_acquisition_pd episode_writer
```

#### Arguments

- 🤖 `robot_name` *(required)*: Name of the robot (e.g., `robert1`, `ur5`, `xarm`, `franka`)
- 📄 `config_file` *(required)*: YAML file listing topics to record, located in the `config/` directory

---

## Configuration ⚙️

Specify topics to record in a YAML file:

```yaml
# config/ur5_topics.yaml
topics:
  - "/joint_states"
  - "/tf"
  - "/camera/image_raw"
  - "/lidar/scan"
```

---

## Output Directory 📁

Recorded data files are stored in:

```
<your-workspace>/src/ros-recorder/data_acquisition_pd/data/<robot_name>/YYYYMMDDTHHMMSSfff
```

where `YYYYMMDDTHHMMSSfff` is the timestamp when recording started.

---

## Teleoperation (Without Collision Awareness) 🎮

### Franka (Simulation)

```bash
ros2 launch data_acquisition_pd bringup_teleoperation_direct.launch.py use_sim_time:=true robot:=franka group_name:=fer_manipulator tool_name:=fer_hand ref_frame:=fer_link0 config_file:=franka_teleop.yaml
```

### Universal Robots (Simulation)

```bash
ros2 launch data_acquisition_pd bringup_teleoperation_moveit.launch.py robot:=ur5_iq use_sim_time:=true controllers_file:=ur5_iq_gz_controllers.yaml config_file:=ur5_iq_teleop.yaml
```

### xArm6 (Simulation)

```bash
ros2 launch data_acquisition_pd bringup_teleoperation_moveit.launch.py robot:=xarm6 trajectory_controller_name:=xarm6_traj_controller gripper_controller_name:=xarm_gripper_traj_controller config_file:=xarm_teleop.yaml
```

### Robert (Simulation)

```bash
ros2 launch rs_bringup robert_gazebo.launch.py x:=0.6 y:=-0.4 psi:=1.5707
ros2 launch data_acquisition_pd bringup_teleoperation_moveit.launch.py robot:=kinova ref_frame:=arm_link_base config_file:=kinova_teleop.yaml tool_name:=arm_end_effector trajectory_controller_name:=arm_controller gripper_controller_name:=gripper_controller use_sim_time:=true teleop_enabled_arg:=true
```

---

## Run GUI 🖥️

Start the graphical user interface:

```bash
ros2 run data_acquisition_pd gui
```

---

## Diffusion Policy ROS2 🧠✨

The repository includes the `diffusion_policy_ros` package for deploying diffusion models on robots.  
You can run a trained diffusion policy checkpoint in a ROS 2 environment and interact with the robot or simulation.

### How to Use

1. **Prepare your environment** (e.g., Gazebo, MoveIt, or real robot).
2. **Configure your policy** in a YAML file (checkpoint path, topics, robot parameters).
3. **Launch the diffusion policy node**:

```bash
ros2 launch diffusion_policy_ros bringup_diffusion_policy_ros.launch.py config_file:=your_policy_config.yaml
```

#### Example Policy Config (`config/robert_diffusion_policy.yaml`):

```yaml
checkpoint: "/path/to/model_checkpoint.pth"
robot_name: "robert"
obs_topic: "/robot/observations"
act_topic: "/robot/actions"
image_topic: "/camera/image_raw"
rate: 10
```

- 🗂️ **checkpoint**: Path to your trained diffusion model.
- 📡 **obs_topic**/**act_topic**: Topics for observations and actions.
- 🖼️ **image_topic**: (Optional) Camera input for vision-based policies.
- ⏱️ **rate**: Policy inference rate (Hz).

---


## Troubleshooting 🧑‍🔧

- Ensure all required ROS 2 dependencies are installed.
- Verify your YAML config file is correctly formatted and exists in `config/`.
- Check available topics with:
  ```bash
  ros2 topic list
  ```
  to confirm your topics are being published.

---

## Contributing 🤝

Contributions are welcome! Please submit pull requests or open issues for enhancements and bug fixes.

---
