"""Launch body_pose node with config; supports use_camera argument for camera or topic input."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    params_file = PathJoinSubstitution(
        [FindPackageShare("body_pose"), "config", "body_pose.yaml"]
    )
    use_camera_arg = DeclareLaunchArgument(
        "use_camera",
        default_value="true",
        description=(
            "Use camera (true) or subscribe to image_topic (false). "
            "Set false when using publish_video."
        ),
    )
    camera_id_arg = DeclareLaunchArgument("camera_id", default_value="1")
    score_threshold_arg = DeclareLaunchArgument(
        "score_threshold", default_value="0.25"
    )
    return LaunchDescription(
        [
            use_camera_arg,
            camera_id_arg,
            score_threshold_arg,
            Node(
                package="body_pose",
                executable="body_pose_node",
                name="body_pose_node",
                output="screen",
                parameters=[
                    params_file,
                    {
                        "use_camera": LaunchConfiguration("use_camera"),
                        "camera_id": LaunchConfiguration("camera_id"),
                        "score_threshold": LaunchConfiguration("score_threshold"),
                    },
                ],
            ),
        ]
    )
