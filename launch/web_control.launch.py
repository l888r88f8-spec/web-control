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
    enable_fault_injector = LaunchConfiguration("enable_fault_injector")
    use_sim_time = LaunchConfiguration("use_sim_time")
    fastdds_profile = EnvironmentVariable(
        "FASTRTPS_DEFAULT_PROFILES_FILE",
        default_value=PathJoinSubstitution(
            [
                FindPackageShare("web_control"),
                "config",
                "fastdds_shm_profile.xml",
            ]
        ),
    )
    cyclonedds_uri = EnvironmentVariable(
        "CYCLONEDDS_URI",
        default_value=[
            "file://",
            PathJoinSubstitution(
                [
                    FindPackageShare("web_control"),
                    "config",
                    "cyclonedds.xml",
                ]
            ),
        ],
    )

    return LaunchDescription(
        [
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
                "enable_fault_injector",
                default_value="true",
                choices=["true", "false"],
                description="Route peer_obstacle_bridge outputs through vehicle fault_injector nodes.",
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
                launch_arguments={
                    "use_sim_time": use_sim_time,
                    "enable_fault_injector": enable_fault_injector,
                }.items(),
                condition=IfCondition(start_coordinator),
            ),
            Node(
                package="web_control",
                executable="web_control_node",
                name="web_control",
                output="screen",
                emulate_tty=True,
                additional_env={
                    "FASTRTPS_DEFAULT_PROFILES_FILE": fastdds_profile,
                    "CYCLONEDDS_URI": cyclonedds_uri,
                },
                arguments=["--dual"],
                parameters=[
                    {"use_sim_time": ParameterValue(use_sim_time, value_type=bool)},
                    config_file,
                    {"cooperative_use_sim_time": ParameterValue(use_sim_time, value_type=bool)},
                ],
            ),
        ]
    )
