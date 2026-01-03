import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    IncludeLaunchDescription,
)
from launch.substitutions import (
    LaunchConfiguration,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource


def launch_setup(context, *args, **kwargs):
    package_prefix = get_package_share_directory("data_acquisition_pd")
    config_file = LaunchConfiguration("config_file").perform(context)

    config_file_path = os.path.join(package_prefix, "config", config_file)

    episode_writer_node = Node(
        name="data_acquisition_pd",
        package="data_acquisition_pd",
        executable="episode_writer",
        output="both",
        parameters=[
            {"config_file_path": config_file_path},
        ],
    )

    return [
        episode_writer_node,
    ]


def generate_launch_description():

    declared_arguments = []

    declared_arguments.append(
        DeclareLaunchArgument(
            "config_file",
            description="Config file name",
            default_value="robot_ur5.yaml",
        )
    )
    return LaunchDescription(
        declared_arguments + [OpaqueFunction(function=launch_setup)]
    )
