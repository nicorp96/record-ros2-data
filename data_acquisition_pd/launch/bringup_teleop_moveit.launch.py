######################################################################################
#          Code is heavily based on the tutorials/examples of the Moveit Documentation
#          https://moveit.picknik.ai/
#
#          University of Applied Sciences, Laboratory of Autonomous Systems (LAS)
######################################################################################

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from moveit_configs_utils import MoveItConfigsBuilder
from launch.substitutions import (
    LaunchConfiguration,
    PythonExpression,
    PathJoinSubstitution,
)
from launch_ros.substitutions import FindPackageShare
from launch.conditions import IfCondition
from pathlib import Path
import os
import xacro


def process_xacro(urdf_file, mappings):
    """Loads a Xacro file and processes it with arguments."""
    print(f"Loading xacro file: {urdf_file}")
    doc = xacro.process_file(urdf_file, mappings=mappings)
    return doc.toxml()


def launch_setup(context, *args, **kwargs):
    robot = LaunchConfiguration("robot").perform(context)
    config_file = LaunchConfiguration("config_file").perform(context)
    use_sim_time = PythonExpression(
        ["'True' if '", LaunchConfiguration("use_sim_time"), "' == 'true' else 'False'"]
    )
    controllers_file = LaunchConfiguration("controllers_file").perform(context)
    sim_gazebo = LaunchConfiguration("sim_gazebo").perform(context)
    fake_sensor_commands = LaunchConfiguration("fake_sensor_commands").perform(context)
    use_fake_hardware = LaunchConfiguration("use_fake_hardware").perform(context)
    urdf_launch_dir = None
    urdf_file_path = None
    mappings = None
    config_file_path = None
    node_list = []
    if robot == "ur5":
        urdf_launch_dir = get_package_share_directory("robot_descriptions")
        initial_joint_controllers = os.path.join(
            urdf_launch_dir,
            "config",
            controllers_file,
        )
        mappings = {
            "name": "ur",
            "sim_gazebo": sim_gazebo,
            "fake_sensor_commands": fake_sensor_commands,
            "use_fake_hardware": use_fake_hardware,
            "simulation_controllers": initial_joint_controllers,
        }

    elif robot == "ur5_iq":
        urdf_launch_dir = get_package_share_directory("robot_descriptions")
        initial_joint_controllers = os.path.join(
            urdf_launch_dir,
            "config",
            "ur5",
            controllers_file,
        )
        mappings = {
            "name": "ur",
            "sim_gazebo": sim_gazebo,
            "fake_sensor_commands": fake_sensor_commands,
            "use_fake_hardware": use_fake_hardware,
            "simulation_controllers": initial_joint_controllers,
        }
        moveit_config = (
            MoveItConfigsBuilder(
                robot_name="ur_with_table", package_name="robot_moveit_config"
            )
            .robot_description(file_path=urdf_file_path, mappings=mappings)
            .robot_description_semantic(Path("srdf") / "ur_iq.srdf.xacro", {"name": "ur"})
            .moveit_cpp(
                file_path=get_package_share_directory("robot_moveit_config")
                + "/config/moveit_py.yaml"
            )
            .robot_description_kinematics(file_path="config/ur5/kinematics.yaml")
            .trajectory_execution(file_path="config/ur5/moveit_controllers.yaml")
            .joint_limits(file_path="config/ur5/joint_limits.yaml")
            .to_moveit_configs()
        )
    elif robot == "xarm6":
        mappings = {
            "ros2_control_plugin": "uf_robot_hardware/UFRobotSystemHardware",
            "robot_ip": "192.168.20.208",
        }
        moveit_config = (
            MoveItConfigsBuilder(robot_name="xarm", package_name="robot_moveit_config")
            .robot_description(file_path=urdf_file_path, mappings=mappings)
            .robot_description_semantic(file_path="srdf/xarm.srdf.xacro")
            .moveit_cpp(
                file_path=get_package_share_directory("robot_moveit_config")
                + "/config/moveit_py.yaml"
            )
            .robot_description_kinematics(file_path="config/xarm/kinematics.yaml")
            .trajectory_execution(file_path="config/xarm/moveit_controllers_real.yaml")
            .joint_limits(file_path="config/xarm/joint_limits.yaml")
            .to_moveit_configs()
        )
    elif robot == "xarm6_fake":
        mappings = {
            "ros2_control_plugin": "uf_robot_hardware/UFRobotFakeSystemHardware",
            "robot_ip": "",
        }
        moveit_config = (
            MoveItConfigsBuilder(robot_name="xarm", package_name="robot_moveit_config")
            .robot_description(file_path=urdf_file_path, mappings=mappings)
            .robot_description_semantic(file_path="srdf/xarm.srdf.xacro")
            .moveit_cpp(
                file_path=get_package_share_directory("robot_moveit_config")
                + "/config/moveit_py.yaml"
            )
            .robot_description_kinematics(file_path="config/xarm/kinematics.yaml")
            .trajectory_execution(file_path="config/xarm/moveit_controllers.yaml")
            .joint_limits(file_path="config/xarm/joint_limits.yaml")
            .to_moveit_configs()
        )
    elif robot == "kinova":
        urdf_launch_dir = get_package_share_directory("rs_description")
        moveit_config = (
        MoveItConfigsBuilder(robot_name="robert", package_name="rs_moveit_config")
            .robot_description(file_path="config/j2n6s300_gazebo.urdf.xacro")
            .trajectory_execution(file_path="config/moveit_controllers.yaml")
            .moveit_cpp(file_path=get_package_share_directory("rs_moveit_config") + "/config/moveit_py.yaml")) 
    else:
        print("Error wrong robot type")

    config_file_path = os.path.join(
            get_package_share_directory("data_acquisition_pd"),
            "config",
            config_file,
        )
    node_list.append(
        Node(
            name="teleop",
            package="data_acquisition_pd",
            executable="teleop_moveit",
            output="both",
            parameters=[
                moveit_config.to_dict(),
                {"use_sim_time": True},
                {"config_file": config_file_path},
            ],
        )
    )

    node_list.append(
        Node(
            package="joy",
            executable="game_controller_node",
            name="game_controller_node",
            output="screen",
            parameters=[{"use_sim_time": use_sim_time}],
        )
    )
    return node_list


def generate_launch_description():

    declared_arguments = []

    declared_arguments.append(
        DeclareLaunchArgument(
            "robot",
            description="Robot Moveit",
            default_value="xarm6",
            choices=["ur5", "ur5_iq", "xarm6", "xarm6_fake", "franka", "kinova"],
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "config_file",
            description="Config File",
            default_value="ur5_iq.yaml",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="True",
            description="Make MoveIt to use simulation time. This is needed for the trajectory planing in simulation.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "teleop_enabled",
            default_value="true",
            description="Enable teleop control node",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "sim_gazebo",
            default_value="false",
            description="Indicate whether robot will run in simulation.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "fake_sensor_commands",
            default_value="false",
            description="Indicate whether robot will run in simulation.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "use_fake_hardware",
            default_value="false",
            description="Indicate whether robot will run in simulation.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "controllers_file",
            default_value="ur_controllers.yaml",
            description="YAML file with the controllers configuration.",
        )
    )

    return LaunchDescription(
        declared_arguments + [OpaqueFunction(function=launch_setup)]
    )
