from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetLaunchConfiguration
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    EnvironmentVariable,
    EqualsSubstitution,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    config_file = LaunchConfiguration("config_file")
    mode = LaunchConfiguration("mode")
    start_coordinator = LaunchConfiguration("start_coordinator")
    use_sim_time = LaunchConfiguration("use_sim_time")

    return LaunchDescription(
        [
            DeclareLaunchArgument("mode", default_value="single", choices=["single", "dual"]),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                choices=["true", "false"],
                description="Use simulation time for dual-vehicle navigation.",
            ),
            DeclareLaunchArgument(
                "start_coordinator",
                default_value="true",
                choices=["true", "false"],
                description="Start the cooperative coordinator and peer obstacle bridge in dual mode.",
            ),
            DeclareLaunchArgument(
                "config_file",
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare("web_control"),
                        "config", "web_control.yaml",
                    ]
                ),
                description="YAML parameter file for web_control.",
            ),
            SetLaunchConfiguration(
                "web_use_sim_time",
                EnvironmentVariable("USE_SIM_TIME", default_value="false"),
                condition=IfCondition(EqualsSubstitution(mode, "single")),
            ),
            SetLaunchConfiguration(
                "web_use_sim_time",
                use_sim_time,
                condition=IfCondition(EqualsSubstitution(mode, "dual")),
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
                condition=IfCondition(PythonExpression([
                    "'", mode, "' == 'dual' and '", start_coordinator, "' == 'true'",
                ])),
            ),
            Node(
                package="web_control",
                executable="web_control_node",
                name="web_control",
                output="screen",
                emulate_tty=True,
                arguments=[PythonExpression(["'--dual' if '", mode, "' == 'dual' else ''"])],
                parameters=[
                    {"use_sim_time": ParameterValue(
                        LaunchConfiguration("web_use_sim_time"),
                        value_type=bool,
                    )},
                    config_file,
                    {"cooperative_use_sim_time": ParameterValue(use_sim_time, value_type=bool)},
                ],
            ),
        ]
    )
