"""Launch file for the DDSM115 driver: hardware interface + controllers."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # --- Launch arguments ---
    serial_port_arg = DeclareLaunchArgument(
        "serial_port",
        default_value="/dev/ttyACM0",
        description="Serial port for the DDSM Driver HAT",
    )
    use_mock_hardware_arg = DeclareLaunchArgument(
        "use_mock_hardware",
        default_value="false",
        description="Use mock hardware for testing without real motors",
    )

    serial_port = LaunchConfiguration("serial_port")
    use_mock_hardware = LaunchConfiguration("use_mock_hardware")

    # --- Robot description (xacro → URDF) ---
    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [
                    FindPackageShare("ddsm115_ros2_driver"),
                    "description",
                    "rena_base.urdf.xacro",
                ]
            ),
            " use_mock_hardware:=",
            use_mock_hardware,
            " serial_port:=",
            serial_port,
        ]
    )
    robot_description = {"robot_description": robot_description_content}

    # --- Controller config ---
    controller_config = PathJoinSubstitution(
        [FindPackageShare("ddsm115_ros2_driver"), "config", "controllers.yaml"]
    )

    # --- Nodes ---
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[robot_description],
    )

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, controller_config],
        output="both",
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    diff_drive_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["diff_drive_controller", "--controller-manager", "/controller_manager"],
    )

    # Chain: start joint_state_broadcaster after control_node is ready,
    # then start diff_drive_controller after joint_state_broadcaster
    delay_diff_drive = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[diff_drive_controller_spawner],
        )
    )

    return LaunchDescription(
        [
            serial_port_arg,
            use_mock_hardware_arg,
            robot_state_publisher,
            control_node,
            joint_state_broadcaster_spawner,
            delay_diff_drive,
        ]
    )
