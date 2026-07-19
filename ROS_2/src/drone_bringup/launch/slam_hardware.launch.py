"""Top-level hardware bringup for the physical Surge Drone.

What this launches:
  * robot_state_publisher   (base_link -> camera_link -> camera_depth_optical_frame TF)
  * MAVROS                  (PX4 <-> ROS 2 bridge over UART serial)
  * v4l2_camera             (monocular camera driver for mono RPi camera)
  * RTAB-Map SLAM           (monocular SLAM mode, subscribing to MAVROS fused odom)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def _include(pkg, launch_file, condition=None, args=None):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare(pkg), "launch", launch_file])),
        condition=condition,
        launch_arguments=(args or {}).items(),
    )

def generate_launch_description():
    fcu_url = LaunchConfiguration("fcu_url")
    gcs_url = LaunchConfiguration("gcs_url")
    tgt_system = LaunchConfiguration("tgt_system")
    
    start_mavros = LaunchConfiguration("start_mavros")
    start_camera = LaunchConfiguration("start_camera")
    start_slam = LaunchConfiguration("start_slam")
    delete_db = LaunchConfiguration("delete_db")
    database_path = LaunchConfiguration("database_path")
    
    # Camera settings
    video_device = LaunchConfiguration("video_device")
    image_width = LaunchConfiguration("image_width")
    image_height = LaunchConfiguration("image_height")

    return LaunchDescription([
        # Pin CycloneDDS as RMW implementation
        SetEnvironmentVariable("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp"),

        # Launch Arguments
        # For Raspberry Pi 4 connecting to Pixhawk Mini: GPIO UART is /dev/ttyAMA0 @ 921600 baud.
        # Alternatively, if connected over USB serial, it might be /dev/ttyACM0 @ 57600/921600.
        DeclareLaunchArgument("fcu_url", default_value="/dev/ttyAMA0:921600",
                              description="MAVROS connection URL to PX4 flight controller"),
        DeclareLaunchArgument("gcs_url", default_value="udp://@",
                              description="GCS connection URL (udp://@ listens on all interfaces)"),
        DeclareLaunchArgument("tgt_system", default_value="1"),
        
        DeclareLaunchArgument("start_mavros", default_value="true"),
        DeclareLaunchArgument("start_camera", default_value="true"),
        DeclareLaunchArgument("start_slam", default_value="true"),
        
        DeclareLaunchArgument("delete_db", default_value="false",
                              description="If true, start a fresh map (delete previous database)"),
        DeclareLaunchArgument("database_path",
                              default_value=os.path.expanduser("~/.ros/rtabmap.db")),
                              
        DeclareLaunchArgument("video_device", default_value="/dev/video0",
                              description="V4L2 camera video device file path"),
        DeclareLaunchArgument("image_width", default_value="640",
                              description="Camera capture frame width"),
        DeclareLaunchArgument("image_height", default_value="480",
                              description="Camera capture frame height"),

        # 1. URDF / TF (robot_state_publisher)
        _include("drone_description", "description.launch.py",
                 args={"use_sim_time": "false"}),

        # 2. MAVROS bridge to physical flight controller
        _include("drone_control", "mavros.launch.py",
                 condition=IfCondition(start_mavros),
                 args={
                     "use_sim_time": "false",
                     "fcu_url": fcu_url,
                     "gcs_url": gcs_url,
                     "tgt_system": tgt_system
                 }),

        # 3. Monocular Raspberry Pi Camera Driver (v4l2_camera)
        Node(
            package="v4l2_camera",
            executable="v4l2_camera_node",
            name="v4l2_camera",
            condition=IfCondition(start_camera),
            parameters=[{
                "video_device": video_device,
                "image_width": image_width,
                "image_height": image_height,
                "pixel_format": "yuyv",  # Standard, widely-supported format
                # Align the camera frame ID with URDF optical frame
                "camera_frame_id": "camera_depth_optical_frame",
                "use_sim_time": False,
            }],
            # Remap v4l2_camera default topics to /camera/image_raw and /camera/camera_info
            remappings=[
                ("/image_raw", "/camera/image_raw"),
                ("/camera_info", "/camera/camera_info")
            ],
            output="screen"
        ),

        # 4. RTAB-Map SLAM in Monocular Mode
        # - We subscribe to the monocular camera (/camera/image_raw).
        # - We set subscribe_depth:=false since there is no depth camera.
        # - We set run_vo:=false and odom_topic:=/mavros/local_position/odom because
        #   we use the fused pose from Pixhawk's EKF2 (which fuses GPS, IMU, and VIO).
        _include("drone_slam", "rtabmap.launch.py",
                 condition=IfCondition(start_slam),
                 args={
                     "use_sim_time": "false",
                     "delete_db": delete_db,
                     "database_path": database_path,
                     "subscribe_depth": "false",
                     "approx_sync": "false",
                     "odom_topic": "/mavros/local_position/odom",
                     "subscribe_odom_info": "false",
                     "grid_from_depth": "false",
                     "run_vo": "false"
                 }),
    ])
