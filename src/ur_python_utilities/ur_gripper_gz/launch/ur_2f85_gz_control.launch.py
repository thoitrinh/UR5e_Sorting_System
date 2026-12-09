# Gazebo Harmonic + UR5e + Robotiq 2F-85
# Physics engine: Gazebo DART (gripper mimic is synchronized by ROS 2 controllers)
# Supports custom world and conveyor model resource path.

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription

from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction
)

from launch.event_handlers import OnProcessExit

from launch.launch_description_sources import (
    PythonLaunchDescriptionSource
)

from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression
)

from launch_ros.actions import Node

from launch_ros.parameter_descriptions import ParameterValue

from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    # =====================================================
    # 1. LAUNCH ARGUMENTS
    # =====================================================

    ur_type = LaunchConfiguration("ur_type")
    gui = LaunchConfiguration("gui")
    gripper = LaunchConfiguration("gripper")

    world_file = LaunchConfiguration("world_file")
    models_path = LaunchConfiguration("models_path")

    # =====================================================
    # 2. GAZEBO RESOURCE PATH
    # =====================================================

    share_root = os.path.dirname(
        get_package_share_directory("ur_description")
    )

    gz_resource_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=[
            share_root,
            os.pathsep,
            models_path,
            os.pathsep,
            os.environ.get("GZ_SIM_RESOURCE_PATH", "")
        ]
    )

    # =====================================================
    # 3. ACTIVE GRIPPER PUBLISHER
    # =====================================================

    active_gripper_pub = Node(
        package="ur_control",
        executable="active_gripper_publisher",
        parameters=[
            {"gripper": gripper}
        ],
        output="screen"
    )

    # =====================================================
    # 4. FORCE / TORQUE FILTER
    # =====================================================

    ft_filter = Node(
        package="ur_control_examples",
        executable="ft_filter",
        arguments=[
            "-t",
            "wrench"
        ],
        parameters=[
            {"use_sim_time": True}
        ],
        output="screen"
    )

    # =====================================================
    # 5. ROBOT DESCRIPTION
    # =====================================================

    pkg = FindPackageShare("ur_gripper_gz")

    controllers_file = PathJoinSubstitution([
        pkg,
        "config",
        "ur_gz_2f85_controllers.yaml"
    ])

    xacro_file = PathJoinSubstitution([
        pkg,
        "urdf",
        "ur_gripper_2f85_gz_software_sync.urdf.xacro"
    ])

    robot_description_content = Command([
        FindExecutable(name="xacro"),
        " ",
        xacro_file,
        " name:=",
        ur_type,
        " ur_type:=",
        ur_type,
        " simulation_controllers:=",
        controllers_file
    ])

    robot_description = {
        "robot_description": ParameterValue(
            robot_description_content,
            value_type=str
        )
    }

    # =====================================================
    # 6. ROBOT STATE PUBLISHER
    # =====================================================

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[
            robot_description,
            {"use_sim_time": True}
        ]
    )

    # =====================================================
    # 7. GAZEBO CLOCK BRIDGE
    # =====================================================

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"
        ],
        output="screen"
    )

    # =====================================================
    # 8. GAZEBO PHYSICS ENGINE + WORLD
    # =====================================================

    # Use the physics engine selected by the world SDF.
    # two_conveyor_test.sdf explicitly selects DART. Do not override it with
    # Bullet Featherstone: the conveyor TrackController relies on contact
    # surface motion, while this gripper uses software-synchronized joints
    # and does not require native Bullet mimic constraints.
    gz_args = PythonExpression([
        "('-r -v3 ' if '",
        gui,
        "' == 'true' else '-s -r -v3 ') + '",
        world_file,
        "'"
    ])

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            FindPackageShare("ros_gz_sim"),
            "/launch/gz_sim.launch.py"
        ]),
        launch_arguments={
            "gz_args": gz_args
        }.items()
    )

    # =====================================================
    # 9. SPAWN UR5e + ROBOTIQ
    # =====================================================

    spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-topic",
            "robot_description",
            "-name",
            ur_type,
            "-allow_renaming",
            "true"
        ]
    )

    spawn_entity_delayed = TimerAction(
        period=4.0,
        actions=[
            spawn_entity
        ]
    )

    # =====================================================
    # 10. CONTROLLER SPAWNER
    # =====================================================

    def spawner(name, *extra):

        return Node(
            package="controller_manager",
            executable="spawner",
            output="screen",
            arguments=[
                name,
                "-c",
                "/controller_manager",
                "--controller-manager-timeout",
                "120",
                *extra
            ]
        )

    jsb = spawner(
        "joint_state_broadcaster"
    )

    jtc = spawner(
        "scaled_joint_trajectory_controller"
    )

    fvc = spawner(
        "forward_velocity_controller",
        "--inactive"
    )

    # =====================================================
    # 11. CARTESIAN COMPLIANCE CONTROLLER
    # =====================================================

    compliance = spawner(
        "cartesian_compliance_controller",
        "--inactive",
        "--controller-ros-args",
        "-r /cartesian_compliance_controller/ft_sensor_wrench:=/wrench/filtered"
    )

    # =====================================================
    # 12. GRIPPER CONTROLLER
    # =====================================================

    gc = spawner(
        "gripper_controller"
    )

    mimic_gc = spawner("gripper_mimic_controller")

    mimic_sync_node = Node(
        package="ur_gripper_gz",
        executable="gripper_mimic_sync.py",
        output="screen",
        parameters=[{"use_sim_time": True}]
    )

    # =====================================================
    # 13. FORCE TORQUE SENSOR
    # =====================================================

    fts = spawner(
        "force_torque_sensor_broadcaster",
        "--controller-ros-args",
        "-r /force_torque_sensor_broadcaster/wrench:=/wrench"
    )

    # =====================================================
    # 14. MOVEIT 2 + RVIZ
    # =====================================================

    moveit_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            FindPackageShare("ur_gripper_gz_moveit_config"),
            "/launch/ur_moveit.launch.py"
        ]),
        launch_arguments={
            "ur_type": ur_type,
            "gripper": gripper,
            "load_gripper": "true",
            "launch_rviz": "true"
        }.items()
    )

    # =====================================================
    # 14. LAUNCH DESCRIPTION
    # =====================================================

    return LaunchDescription([

        # Environment
        gz_resource_path,

        # Arguments
        DeclareLaunchArgument(
            "ur_type",
            default_value="ur5e"
        ),

        DeclareLaunchArgument(
            "gui",
            default_value="true"
        ),

        DeclareLaunchArgument(
            "gripper",
            default_value="robotiq_2f85"
        ),

        DeclareLaunchArgument(
            "world_file",
            default_value="empty.sdf"
        ),

        DeclareLaunchArgument(
            "models_path",
            default_value=""
        ),

        # Main nodes
        robot_state_publisher,
        clock_bridge,
        active_gripper_pub,
        ft_filter,

        # Gazebo
        gz_sim,

        # Spawn robot
        spawn_entity_delayed,

        # Controller sequence
        RegisterEventHandler(
            OnProcessExit(
                target_action=spawn_entity,
                on_exit=[
                    jsb
                ]
            )
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=jsb,
                on_exit=[
                    fts,
                    jtc
                ]
            )
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=jtc,
                on_exit=[
                    fvc,
                    compliance,
                    gc
                ]
            )
        ),

        # Start software mimic controller and synchronizer after gripper controller.
        RegisterEventHandler(
            OnProcessExit(target_action=gc, on_exit=[mimic_gc])
        ),
        RegisterEventHandler(
            OnProcessExit(
                target_action=mimic_gc,
                on_exit=[mimic_sync_node, moveit_bringup]
            )
        )

    ])
