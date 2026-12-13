from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue
from launch_ros.substitutions import FindPackageShare

CONTROLLERS = ("joint_state_broadcaster", "arm_controller", "human_controller")


def generate_launch_description() -> LaunchDescription:
    pkg_share = FindPackageShare("cbf_safety_bringup")
    xacro_file = PathJoinSubstitution([pkg_share, "description", "panda_human.urdf.xacro"])
    controllers_file = PathJoinSubstitution([pkg_share, "config", "controllers.yaml"])

    robot_description = ParameterValue(
        Command(
            [
                FindExecutable(name="xacro"),
                " ",
                xacro_file,
                " headless:=",
                LaunchConfiguration("headless"),
                " sim_speed_factor:=",
                LaunchConfiguration("sim_speed_factor"),
            ]
        ),
        value_type=str,
    )

    state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
        output="screen",
    )

    # Стандартный узел MuJoCo + controller_manager из ros-jazzy-mujoco-ros2-control.
    control_node = Node(
        package="mujoco_ros2_control",
        executable="ros2_control_node",
        parameters=[
            {"use_sim_time": True},
            ParameterFile(controllers_file),
        ],
        output="screen",
        on_exit=Shutdown(),
    )

    # Единый spawner активирует контроллеры по очереди без конкуренции за блокировку.
    spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[*CONTROLLERS, "--controller-manager-timeout", "60"],
        output="screen",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("headless", default_value="false"),
            DeclareLaunchArgument("sim_speed_factor", default_value="1.0"),
            state_publisher,
            control_node,
            spawner,
        ]
    )
