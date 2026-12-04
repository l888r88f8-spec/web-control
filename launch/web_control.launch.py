from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    config_file = LaunchConfiguration("config_file")
    mode = LaunchConfiguration("mode")
    start_coordinator = LaunchConfiguration("start_coordinator")

    return LaunchDescription(
        [
            DeclareLaunchArgument("mode", default_value="single", choices=["single", "dual"]),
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
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([
                        FindPackageShare("dddmr_coop_navigation"),
                        "launch",
                        "coop_coordinator.launch.py",
                    ]),
                ),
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
                        EnvironmentVariable("USE_SIM_TIME", default_value="false"),
                        value_type=bool,
                    )},
                    config_file,
                ],
            ),
        ]
    )
