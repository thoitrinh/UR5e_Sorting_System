import os

from ament_index_python.packages import get_package_share_directory, get_package_prefix

from launch import LaunchDescription

from launch.actions import (
    IncludeLaunchDescription,
    LogInfo,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction
)

from launch.event_handlers import OnProcessExit

from launch.launch_description_sources import (
    PythonLaunchDescriptionSource
)

from launch_ros.actions import Node


def generate_launch_description():

    # =====================================================
    # 1. PACKAGE PATHS
    # =====================================================

    gazebo_share = get_package_share_directory(
        "ur_gripper_gz"
    )

    # Gazebo Harmonic runtime attachment system plugin.
    attachment_prefix = get_package_prefix("runtime_link_attacher")
    attachment_plugin_dir = os.path.join(attachment_prefix, "lib")
    attachment_plugin_path = SetEnvironmentVariable(
        name="GZ_SIM_SYSTEM_PLUGIN_PATH",
        value=[attachment_plugin_dir, os.pathsep, os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH", "")]
    )


    simulation_share = get_package_share_directory(
        "ur5e_simulation"
    )

    # =====================================================
    # 2. WORLD AND MODEL PATHS
    # =====================================================

    world_file = os.path.join(
        simulation_share,
        "worlds",
        "two_conveyor_test.sdf"
    )

    models_path = os.path.join(
        simulation_share,
        "models"
    )

    # =====================================================
    # 3. GAZEBO + UR5e + ROBOTIQ 2F-85
    # =====================================================

    gazebo_launch = IncludeLaunchDescription(

        PythonLaunchDescriptionSource(
            os.path.join(
                gazebo_share,
                "launch",
                "ur_2f85_gz_control.launch.py"
            )
        ),

        launch_arguments={

            "ur_type": "ur5e",

            "gui": "true",

            "gripper": "robotiq_2f85",

            "world_file": world_file,

            "models_path": models_path

        }.items()

    )

    # =====================================================
    # 4. CONVEYOR ROS-GAZEBO BRIDGE
    # =====================================================

    conveyor_bridge = Node(

        package="ros_gz_bridge",

        executable="parameter_bridge",

        name="conveyor_bridge",

        arguments=[

            # Zone 1 velocity command
            "/conveyor/zone1/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double",

            # Zone 2 velocity command
            "/conveyor/zone2/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double",

            # Zone 1 odometry
            "/conveyor/zone1/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry",

            # Zone 2 odometry
            "/conveyor/zone2/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry"

        ],

        output="screen"

    )

    # =====================================================
    # 5. CAMERA ROS-GAZEBO BRIDGE
    # =====================================================

    camera_bridge = Node(

        package="ros_gz_bridge",

        executable="parameter_bridge",

        name="camera_bridge",

        arguments=[

            # RGB image: Gazebo -> ROS 2
            "/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",

            # Camera information: Gazebo -> ROS 2
            "/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo"

        ],

        output="screen"

    )

    # =====================================================
    # 6. MOVEIT PLANNING SCENE
    # =====================================================

    planning_scene_node = Node(

        package="ur5e_simulation",

        executable="planning_scene_setup",

        name="planning_scene_setup",

        output="screen"

    )

    # Color detector consumes the bridged Gazebo RGB stream.
    color_detector = Node(
        package="color_detection",
        executable="color_detector",
        name="color_detection_node",
        output="screen",
        parameters=[{"use_sim_time": True}]
    )

    # The pick controller is started only after the static planning scene
    # has been applied. Motion execution is explicitly enabled for this
    # complete conveyor simulation launch.
    pick_controller = Node(
        package="ur5e_pick_control",
        executable="moveit_connection",
        name="ur5e_moveit_connection",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "execute_motion": True,
            # Gazebo model has wrist_3_link; gripper_tip_link is a MoveIt-only TCP.
            "gazebo_robot_model": "ur5e",
            "gazebo_gripper_link": "wrist_3_link",
            # Preserve a previously saved HOME pose. If no HOME file exists,
            # the controller captures the current six-joint state once.
            "capture_home": False,
            # gripper_tip_link is now calibrated at the actual fingertip center.
            "pick_tcp_offset": 0.0,
            "approach_height": 0.08,
            "lift_height": 0.18,
            "bin_drop_z": 0.315,
            "bin_approach_height": 0.12,
            "transit_height": 0.85,
            "velocity_scale": 0.30,
            "acceleration_scale": 0.25,
            "cartesian_step": 0.005,
            "gripper_open_position": 0.0,
            "gripper_close_position": 0.60,
            "gripper_max_effort": 50.0
        }]
    )

    conveyor_manager = Node(
        package="conveyor_manager",
        executable="conveyor_manager_node",
        name="conveyor_manager",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "model_directory": os.path.join(
                simulation_share, "models", "workpiece"),
            "conveyor_speed": 0.14,
            "spawn_interval": 3.0,
            "minimum_spawn_gap": 0.55,
            "serial_feed": False,
            # 0 = unlimited total production. Keep a bounded queue on the belts.
            "max_total_products": 0,
            "max_active_products": 4
        }]
    )

    def start_pipeline_after_scene(event, context):
        if event.returncode != 0:
            return [LogInfo(
                msg="Planning Scene setup failed; refusing to start conveyor and robot pick cycle."
            )]
        return [pick_controller, conveyor_manager]

    # =====================================================
    # 7. LAUNCH SEQUENCE
    # =====================================================

    return LaunchDescription([

        # Ensure Gazebo can load the runtime fixed-joint attachment plugin.
        attachment_plugin_path,

        # Start Gazebo, UR5e and Robotiq
        gazebo_launch,

        # Start conveyor bridge
        conveyor_bridge,

        # Start camera bridge and color detector
        camera_bridge,
        color_detector,

        # Wait for the UR, controllers and the single MoveIt instance.
        # planning_scene_setup exits after applying the static world geometry.
        TimerAction(
            period=30.0,
            actions=[planning_scene_node]
        ),

        # Start pick/place and conveyor only after the scene setup process exits.
        RegisterEventHandler(
            OnProcessExit(
                target_action=planning_scene_node,
                on_exit=start_pipeline_after_scene
            )
        )

    ])
