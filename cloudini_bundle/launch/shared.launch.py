"""Run the encoder and decoder in one process with a shared transport."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    components = [
        ComposableNode(
            package="cloudini_bundle", plugin="cloudini_bundle::BundleNode",
            name="bundle_" + mode,
            parameters=[{"mode": mode, "topics": LaunchConfiguration("topics"),
                         "bundle_topic": LaunchConfiguration("bundle_topic")},
                        {"resolution": LaunchConfiguration("resolution"), "residual_mode": "signed",
                         "storage_mode": LaunchConfiguration("storage_mode"),
                         "coordinate_format": LaunchConfiguration("coordinate_format"),
                         "geometry_codec": LaunchConfiguration("geometry_codec")}
                        if mode == "encode" else {"prefix": LaunchConfiguration("prefix")}],
            extra_arguments=[{"use_intra_process_comms": True}],
        )
        for mode in ("encode", "decode")
    ]
    return LaunchDescription([
        DeclareLaunchArgument("topics", default_value="[/lidar/points, /lidar/ground, /lidar/obstacles]"),
        DeclareLaunchArgument("bundle_topic", default_value="/cloudini/bundle"),
        DeclareLaunchArgument("prefix", default_value="/restored"),
        DeclareLaunchArgument("storage_mode", default_value="auto"),
        DeclareLaunchArgument("coordinate_format", default_value="auto"),
        DeclareLaunchArgument("geometry_codec", default_value="default"),
        DeclareLaunchArgument("resolution", default_value="0.0"),
        ComposableNodeContainer(
            name="cloudini_container", namespace="", package="rclcpp_components",
            executable="component_container_mt", composable_node_descriptions=components,
            output="screen"),
    ])
