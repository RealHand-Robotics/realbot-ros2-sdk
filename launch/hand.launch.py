from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


DEFAULT_POLL_INTERVALS_JSON = (
    '{"angle": 0.03333333333333333, '
    '"force_sensor": 0.06666666666666667, '
    '"torque": 0.2, '
    '"speed": 0.5, '
    '"acceleration": 0.5, '
    '"temperature": 1.0, '
    '"current": 0.5, '
    '"fault": 1.0}'
)


def generate_launch_description():
    model = LaunchConfiguration("model")
    side = LaunchConfiguration("side")
    interface_name = LaunchConfiguration("interface_name")
    interface_type = LaunchConfiguration("interface_type")
    poll_on_start = LaunchConfiguration("poll_on_start")
    enable_on_start = LaunchConfiguration("enable_on_start")
    stream_on_start = LaunchConfiguration("stream_on_start")
    stream_queue_size = LaunchConfiguration("stream_queue_size")
    poll_intervals_json = LaunchConfiguration("poll_intervals_json")

    return LaunchDescription(
        [
            DeclareLaunchArgument("model", default_value="L6"),
            DeclareLaunchArgument("side", default_value="left"),
            DeclareLaunchArgument("interface_name", default_value="can0"),
            DeclareLaunchArgument("interface_type", default_value="socketcan"),
            DeclareLaunchArgument("poll_on_start", default_value="true"),
            DeclareLaunchArgument("enable_on_start", default_value="true"),
            DeclareLaunchArgument("stream_on_start", default_value="true"),
            DeclareLaunchArgument("stream_queue_size", default_value="300"),
            DeclareLaunchArgument(
                "poll_intervals_json", default_value=DEFAULT_POLL_INTERVALS_JSON
            ),
            Node(
                package="realhand_ros2",
                executable="realhand_hand_node",
                name="realhand_hand_node",
                output="screen",
                parameters=[
                    {
                        # Launch substitutions such as ``interface_name:=0``
                        # are otherwise parsed as integers by ROS parameter
                        # YAML.  The hand node's transport identifiers are
                        # always strings (including libcanbus analyser "0").
                        "model": ParameterValue(model, value_type=str),
                        "side": ParameterValue(side, value_type=str),
                        "interface_name": ParameterValue(
                            interface_name, value_type=str
                        ),
                        "interface_type": ParameterValue(
                            interface_type, value_type=str
                        ),
                        "poll_on_start": ParameterValue(
                            poll_on_start, value_type=bool
                        ),
                        "enable_on_start": ParameterValue(
                            enable_on_start, value_type=bool
                        ),
                        "stream_on_start": ParameterValue(
                            stream_on_start, value_type=bool
                        ),
                        "stream_queue_size": ParameterValue(
                            stream_queue_size, value_type=int
                        ),
                        "poll_intervals_json": ParameterValue(
                            poll_intervals_json, value_type=str
                        ),
                    }
                ],
            ),
        ]
    )
