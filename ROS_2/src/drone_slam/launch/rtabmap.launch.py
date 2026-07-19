"""RTAB-Map RGB-D visual SLAM for the drone's depth camera.

Two nodes:
  rgbd_odometry : visual odometry from RGB-D  -> owns TF  odom -> base_link, publishes /odom
  rtabmap       : graph SLAM + map building    -> owns TF  map  -> odom

Camera topics (published by the Gazebo libgazebo_ros_camera depth plugin):
  /camera/image_raw            (rgb)
  /camera/camera_info
  /camera/depth/image_raw      (32FC1 metric depth, aligned to color)

Outputs consumed by RViz:
  /rtabmap/cloud_map  (3D point cloud map)
  /rtabmap/grid_map   (2D occupancy grid, projected from depth)
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.conditions import IfCondition
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    delete_db = LaunchConfiguration("delete_db")
    rtabmap_viz = LaunchConfiguration("rtabmap_viz")
    database_path = LaunchConfiguration("database_path")
    subscribe_depth = LaunchConfiguration("subscribe_depth")
    subscribe_rgb = LaunchConfiguration("subscribe_rgb")
    approx_sync = LaunchConfiguration("approx_sync")
    odom_topic = LaunchConfiguration("odom_topic")
    subscribe_odom_info = LaunchConfiguration("subscribe_odom_info")
    grid_from_depth = LaunchConfiguration("grid_from_depth")
    run_vo = LaunchConfiguration("run_vo")

    # Topic remaps shared by both nodes.
    remaps = [
        ("rgb/image", "/camera/image_raw"),
        ("rgb/camera_info", "/camera/camera_info"),
        ("depth/image", "/camera/depth/image_raw"),
        ("odom", odom_topic),
    ]

    # rgbd_odometry can fuse an IMU to stay robust through fast motion / motion blur and to keep
    # gravity (roll/pitch) observable. PX4's EKF already fuses the IMU, so MAVROS re-publishes a
    # clean, oriented /mavros/imu/data we can feed straight in.
    odom_remaps = remaps + [("imu", "/mavros/imu/data")]

    # Common subscription/sync settings.
    common = {
        "frame_id": "base_link",
        "use_sim_time": use_sim_time,
        "subscribe_depth": subscribe_depth,
        "subscribe_rgb": subscribe_rgb,
        "approx_sync": approx_sync,          # tolerate tiny stamp differences between rgb & depth
        "approx_sync_max_interval": 0.02,
        # BEST_EFFORT (2) image subscriptions: rgbd_odometry/rtabmap process each frame slowly,
        # and as RELIABLE readers they made Gazebo's RELIABLE camera writer block on their ACKs
        # (writer cache filling), which stalled the PX4 lockstep. Best-effort = fire-and-forget,
        # so Gazebo never waits — correct QoS for high-rate sensor streams anyway.
        "qos": 2,
    }

    # Namespace both nodes under /rtabmap so their topics match the documented design
    # (/rtabmap/cloud_map, /rtabmap/grid_map) and what RViz subscribes to. Without this,
    # rtabmap publishes /cloud_map at the ROOT while RViz listens on /rtabmap/cloud_map, so
    # the map is never assembled (lazy publish, no real subscriber) nor displayed. odom/odom_info
    # stay matched between the two nodes since both share the namespace; the camera remaps below
    # are absolute (/camera/*) so they are unaffected; TF frame_ids are names, not topics.
    rgbd_odometry = Node(
        package="rtabmap_odom", executable="rgbd_odometry", name="rgbd_odometry",
        namespace="rtabmap",
        output="screen",
        condition=IfCondition(run_vo),
        parameters=[common | {
            "odom_frame_id": "odom",
            "publish_tf": True,             # rgbd_odometry OWNS odom -> base_link
            # Fuse IMU (gravity-aligns the pose, survives blur). Don't block startup on it: if
            # MAVROS is slow/absent, wait_imu_to_init=False still lets VO bootstrap from images.
            "wait_imu_to_init": False,
            # --- anti-fragmentation tuning ---------------------------------------------
            # Over the sim world's sparse ground the downward cam often saw <12 features, so VO
            # kept resetting and rtabmap started a NEW map each time (one autonomous flight came
            # out as 69 disconnected fragments). Pull more, cheaper features and tolerate fewer
            # inliers so VO survives feature-poor patches and the map stays a single graph.
            "Odom/ResetCountdown": "5",     # ride out brief dropouts before declaring VO lost
            "Vis/MinInliers": "8",          # was 12; accept weaker-but-valid registrations
            "Vis/MaxFeatures": "1500",      # extract more candidates per frame
            "GFTT/QualityLevel": "0.0001",  # lower corner-quality bar -> features on sparse ground
            "GFTT/MinDistance": "5.0",      # was 7; allow denser feature spacing
            "Odom/GuessMotion": "true",     # use previous motion as a guess -> fewer lost frames
        }],
        remappings=odom_remaps,
    )

    rtabmap = Node(
        package="rtabmap_slam", executable="rtabmap", name="rtabmap",
        namespace="rtabmap",
        output="screen",
        parameters=[common | {
            "subscribe_odom_info": subscribe_odom_info,
            "publish_tf": True,             # rtabmap OWNS map -> odom
            "database_path": database_path, # where the persistent .db map is written
            "Rtabmap/DetectionRate": "1.0",
            "RGBD/NeighborLinkRefining": "true",
            "Reg/Force3DoF": "false",       # drone moves in full 3D, not planar
            # VISUAL registration, NOT ICP. The camera looks down at near-flat ground, where ICP
            # is degenerate (it can slide freely in the ground plane) so it REJECTS loop closures
            # — reprocessing a flight with ICP accepted 0/190 candidates, with Vis 72. Visual
            # feature matching constrains the in-plane motion, so loops actually close.
            "Reg/Strategy": "0",                  # 0=Vis, 1=ICP, 2=Vis+ICP
            "RGBD/LoopClosureReextractFeatures": "true",  # dense features for loop verification
            # ---- drift fix: level the map (IMU gravity) + close loops on overlap ----
            # Raw maps tilted ~9 deg and drifted. Gravity prior keeps the map level; appearance +
            # spatial loop closure over the overlapping lawnmower lanes / return-to-start corrects
            # accumulated drift. Keep all nodes in working memory (MemoryThr 0) so the revisit at
            # the end can still match the start — fine for these short coverage missions.
            "Optimizer/GravitySigma": "0.3",      # IMU gravity prior strength (needs imu topic)
            "Rtabmap/MemoryThr": "0",             # unlimited WM: every node stays a loop candidate
            "Rtabmap/LoopThr": "0.08",            # accept loop hypotheses a bit more readily
            "RGBD/ProximityBySpace": "true",      # link nearby past poses (overlapping lanes)
            "RGBD/ProximityMaxGraphDepth": "50",
            "RGBD/ProximityPathMaxNeighbors": "10",
            "RGBD/AngularUpdate": "0.05",         # add nodes on small rotations too (denser graph)
            "RGBD/LinearUpdate": "0.05",
            # ---- occupancy grid settings ----
            "Grid/FromDepth": grid_from_depth,
            "Grid/3D": "true",
            "Grid/CellSize": "0.03",              # was 0.05 -> finer, more detailed map
            "Grid/RangeMax": "6.0",
            "Grid/RayTracing": "true",
            "Grid/MaxGroundHeight": "0.1",
            "Grid/MaxObstacleHeight": "2.0",
            "Grid/NormalsSegmentation": "true",
        }],
        remappings=remaps + [("imu", "/mavros/imu/data")],
        # "-d" deletes the previous database on start for a clean map each run.
        arguments=[PythonExpression(["'-d' if '", delete_db, "' == 'true' else ''"])],
    )

    rtabmap_viz_node = Node(
        package="rtabmap_viz", executable="rtabmap_viz", name="rtabmap_viz",
        output="screen",
        condition=IfCondition(rtabmap_viz),
        parameters=[common],
        remappings=remaps,
    )

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("delete_db", default_value="true",
                              description="Start a fresh map (-d wipes the db at launch). "
                                          "Set false to keep appending to the existing map."),
        DeclareLaunchArgument("database_path",
                              default_value=os.path.expanduser("~/.ros/rtabmap.db"),
                              description="Persistent SLAM database; export maps from it with "
                                          "scripts/save_map.sh."),
        DeclareLaunchArgument("rtabmap_viz", default_value="false",
                              description="RTAB-Map's own GUI (separate from RViz)"),
        DeclareLaunchArgument("subscribe_depth", default_value="true"),
        DeclareLaunchArgument("subscribe_rgb", default_value="true"),
        DeclareLaunchArgument("approx_sync", default_value="true"),
        DeclareLaunchArgument("odom_topic", default_value="odom"),
        DeclareLaunchArgument("subscribe_odom_info", default_value="true"),
        DeclareLaunchArgument("grid_from_depth", default_value="true"),
        DeclareLaunchArgument("run_vo", default_value="true"),
        rgbd_odometry,
        rtabmap,
        rtabmap_viz_node,
    ])
