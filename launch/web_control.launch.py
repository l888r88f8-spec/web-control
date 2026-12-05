from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    EnvironmentVariable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config_file = LaunchConfiguration("config_file")
    start_coordinator = LaunchConfiguration("start_coordinator")
    use_sim_time = LaunchConfiguration("use_sim_time")

    return LaunchDescription(
        [
            # Kept for backward compatibility with existing launch invocations;
            # single and dual modes are now unified on the distributed fleet base.
            DeclareLaunchArgument(
                "mode",
                default_value="unified",
                choices=["unified", "dual", "single"],
                description="Deprecated; web_control now always runs in unified distributed fleet mode.",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value=EnvironmentVariable("USE_SIM_TIME", default_value="false"),
                choices=["true", "false"],
                description="Use simulation clock across coordinator, Web, and online vehicle boards.",
            ),
            DeclareLaunchArgument(
                "start_coordinator",
                default_value="true",
                choices=["true", "false"],
                description="Start the cooperative mission coordinator and peer obstacle bridge.",
            ),
            DeclareLaunchArgument(
                "config_file",
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare("web_control"),
                        "config",
                        "web_control.yaml",
                    ]
                ),
                description="YAML parameter file for web_control.",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([
                        FindPackageShare("dddmr_coop_navigation"),
                        "launch",
                        "coop_coordinator.launch.py",
                    ]),
                ),
                launch_arguments={"use_sim_time": use_sim_time}.items(),
                condition=IfCondition(start_coordinator),
            ),
            Node(
                package="web_control",
                executable="web_control_node",
                name="web_control",
                output="screen",
                emulate_tty=True,
                arguments=["--dual"],
                parameters=[
                    {"use_sim_time": ParameterValue(use_sim_time, value_type=bool)},
                    config_file,
                    {"cooperative_use_sim_time": ParameterValue(use_sim_time, value_type=bool)},
                ],
            ),
        ]
    )
