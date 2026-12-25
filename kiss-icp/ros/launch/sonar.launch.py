"""
KISS-ICP Sonar Launch with SVIn Loose Coupling

When use_external_odom is True, KISS-ICP subscribes to SVIn's VIO odometry
and uses it as the initial guess for ICP registration instead of the
constant velocity model. Loop closure still runs on sonar point clouds

Usage:
  # Without SVIn loose coupling 
  ros2 launch kiss_icp sonar.launch.py

  # With SVIn loose coupling:
  ros2 launch kiss_icp sonar.launch.py use_external_odom:=true

Pass bagfile:=/path/to/bag to play a bag, and save_directory:=/path/ to choose
where the map and trajectory are written (default ~/kiss_icp_results/).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    kiss_icp_pkg = FindPackageShare("kiss_icp")
    kiss_icp_config = os.path.join(
        get_package_share_directory("kiss_icp"), "config", "sonar_config.yaml"
    )

    try:
        slc_config = os.path.join(
            get_package_share_directory("simple_loop_closure"), "config", "simple_loop_closure.yaml"
        )
    except Exception:
        slc_config = ""

    use_sim_time = LaunchConfiguration("use_sim_time", default="true")
    visualize = LaunchConfiguration("visualize", default="true")
    use_loop_closure = LaunchConfiguration("use_loop_closure", default="false")
    bagfile = LaunchConfiguration("bagfile",
        default="")
    rate = LaunchConfiguration("rate", default="1.0")
    config_file = LaunchConfiguration("config_file", default=kiss_icp_config)

    # LOOSE COUPLING parameters
    use_external_odom = LaunchConfiguration("use_external_odom", default="false")
    external_odom_topic = LaunchConfiguration("external_odom_topic", default="/okvis_odometry")

    return LaunchDescription([
        DeclareLaunchArgument("bagfile", default_value=bagfile),
        DeclareLaunchArgument("rate", default_value="1.0"),
        DeclareLaunchArgument("save_directory",
                              default_value=os.path.expanduser("~/kiss_icp_results/")),
        DeclareLaunchArgument("visualize", default_value="true"),
        DeclareLaunchArgument("use_loop_closure", default_value="false"),
        DeclareLaunchArgument("config_file", default_value=kiss_icp_config),
        DeclareLaunchArgument("use_external_odom", default_value="false",
                              description="Use SVIn VIO as initial guess for ICP"),
        DeclareLaunchArgument("external_odom_topic", default_value="/okvis_odometry",
                              description="External odometry topic from SVIn"),

        # ---- KISS-ICP Odometry ----
        Node(
            package="kiss_icp",
            executable="kiss_icp_node",
            name="kiss_icp_node",
            output="screen",
            remappings=[
                ("pointcloud_topic", "/sonar_3d/point_cloud"),
            ],
            parameters=[
                {
                    "base_frame": "",
                    "lidar_odom_frame": "odom",
                    "publish_odom_tf": True,
                    "invert_odom_tf": True,
                    "publish_debug_clouds": True,
                    "use_sim_time": use_sim_time,
                    "position_covariance": 0.1,
                    "orientation_covariance": 0.1,
                    "use_external_odom": use_external_odom,
                    "external_odom_topic": external_odom_topic,
                },
                config_file,
            ],
        ),

        # ---- Simple Loop Closure ----
        Node(
            package="simple_loop_closure",
            executable="simple_loop_closure_node",
            name="simple_loop_closure",
            output="screen",
            condition=IfCondition(use_loop_closure),
            remappings=[
                ("/cloud", "/kiss/frame"),
                ("/odometry", "/kiss/odometry"),
            ],
            parameters=[
                {
                    "use_sim_time": use_sim_time,
                    "mapped_cloud": False,
                    "time_stamp_tolerance": 0.01,
                    "keyframe_dist_th": 1.0,
                    "keyframe_angular_dist_th": 0.5,
                    "loop_search_time_diff_th": 60.0,
                    "loop_search_dist_diff_th": 50.0,
                    "loop_search_angular_dist_th": 3.1415,
                    "loop_search_frame_interval": 3,
                    "search_radius": 10.0,
                    "target_frame_num": 20,
                    "target_voxel_leaf_size": 0.0,
                    "source_voxel_leaf_size": 0.0,
                    "vis_map_voxel_leaf_size": 0.4,
                    "fitness_score_th": 0.15,
                    "vis_map_cloud_frame_interval": 3,
                },
            ],
        ),

        # ---- Map Saver ----
        Node(
            package="kiss_icp",
            executable="map_saver_node",
            name="map_saver_node",
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,
                "save_directory": LaunchConfiguration("save_directory"),
            }],
        ),

        # ---- RViz2 ----
        Node(
            package="rviz2",
            executable="rviz2",
            output="screen",
            arguments=[
                "-d",
                PathJoinSubstitution([kiss_icp_pkg, "rviz", "kiss_icp.rviz"]),
            ],
            condition=IfCondition(visualize),
        ),

        # ---- Bag Playback ----
        TimerAction(
            period=2.0,
            condition=IfCondition(PythonExpression(["'", bagfile, "' != ''"])),
            actions=[
                ExecuteProcess(
                    cmd=[
                        "ros2", "bag", "play",
                        "--rate", LaunchConfiguration("rate"),
                        LaunchConfiguration("bagfile"),
                        "--clock", "1000.0",
                    ],
                    output="screen",
                ),
            ],
        ),
    ])