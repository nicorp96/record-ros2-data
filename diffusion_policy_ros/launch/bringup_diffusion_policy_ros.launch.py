import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
)
from launch.substitutions import (
    LaunchConfiguration,
    PythonExpression,
)
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from pathlib import Path
from moveit_configs_utils import MoveItConfigsBuilder

def launch_setup(context, *args, **kwargs):
    robot = LaunchConfiguration("robot").perform(context)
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
    cfg_pkg = get_package_share_directory("diffusion_policy_ros")
    if robot == "ur5":
        urdf_launch_dir = get_package_share_directory("robot_descriptions")
        initial_joint_controllers = os.path.join(
            urdf_launch_dir,
            "config",
            controllers_file,
        )
        config_file_path = os.path.join(
            cfg_pkg,
            "config",
            "ur5_diffusion_policy.yaml",
        )
        mappings = {
            "name": "ur",
            "sim_gazebo": sim_gazebo,
            "fake_sensor_commands": fake_sensor_commands,
            "use_fake_hardware": use_fake_hardware,
            "simulation_controllers": initial_joint_controllers,
        }
        state_config_path = os.path.join(
            cfg_pkg,
            "config",
            "state",
            "ur5_sim_state_config.yaml",
        )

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
            .robot_description_semantic(Path("srdf") / "ur.srdf.xacro", {"name": "ur"})
            .moveit_cpp(
                file_path=get_package_share_directory("robot_moveit_config")
                + "/config/moveit_py.yaml"
            )
            .robot_description_kinematics(file_path="config/ur5/kinematics.yaml")
            .trajectory_execution(file_path="config/ur5/moveit_controllers.yaml")
            .joint_limits(file_path="config/ur5/joint_limits.yaml")
            .to_moveit_configs()
        )
        config_file_path = os.path.join(
            cfg_pkg,
            "config",
            "ur5_iq_diffusion_policy.yaml",
        )
        state_config_path = os.path.join(
            cfg_pkg,
            "config",
            "state",
            "ur5_iq_sim_state_config.yaml",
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
        config_file_path = os.path.join(
            cfg_pkg,
            "config",
            "xarm6_diffusion_policy.yaml",
        )
        state_config_path = os.path.join(
            cfg_pkg,
            "config",
            "state",
            "xarm6_sim_state_config.yaml",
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
        config_file_path = os.path.join(
            cfg_pkg,
            "config",
            "xarm_diffusion_policy.yaml",
        )
        state_config_path = os.path.join(
            cfg_pkg,
            "config",
            "state",
            "xarm6_sim_state_config.yaml",
        )
    elif robot == "franka":
        config_file_path = os.path.join(
            cfg_pkg,
            "config",
            "franka_diffusion_policy.yaml",
        )
        state_config_path = os.path.join(
            cfg_pkg,
            "config",
            "state",
            "franka_sim_state_config.yaml",
        )
    elif robot == "kinova":
        urdf_launch_dir = get_package_share_directory("rs_description")
        config_file_path = os.path.join(
            cfg_pkg,
            "config",
            "robert_diffusion_policy.yaml",
        )
        moveit_config = (
        MoveItConfigsBuilder(robot_name="robert", package_name="rs_moveit_config")
            .robot_description(file_path="config/j2n6s300_gazebo.urdf.xacro")
            .trajectory_execution(file_path="config/moveit_controllers.yaml")
            .moveit_cpp(file_path=get_package_share_directory("rs_moveit_config") + "/config/moveit_py.yaml"))
        
        state_config_path = os.path.join(
            cfg_pkg,
            "config",
            "state",
            "robert_sim_state_config.yaml",
        )
    else:
        print("Error wrong robot type")
        
    diff_policy_node = Node(
        name="diffusion_policy_node",
        package="diffusion_policy_ros",
        executable="main_run",
        output="both",
        parameters=[moveit_config.to_dict(), {"use_sim_time": True}, 
                    {"config_policy_path": config_file_path},
                    {"config_file_path": state_config_path}],
    )

    return [
        diff_policy_node,
    ]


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
            "use_sim_time",
            default_value="True",
            description="Make MoveIt to use simulation time. This is needed for the trajectory planing in simulation.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "sim_gazebo",
            default_value="True",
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
