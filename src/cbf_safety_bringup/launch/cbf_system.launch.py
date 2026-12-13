import lifecycle_msgs.msg
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.events import matches_action
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode, Node
from launch_ros.events.lifecycle import ChangeState
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    pkg_share = FindPackageShare("cbf_safety_bringup")
    sim_time = {"use_sim_time": True}

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([pkg_share, "launch", "simulation.launch.py"])),
        launch_arguments={
            "headless": LaunchConfiguration("headless"),
            "sim_speed_factor": LaunchConfiguration("sim_speed_factor"),
        }.items(),
    )

    safety_driver = Node(
        package="cbf_safety_driver",
        executable="cbf_safety_driver_node",
        parameters=[{"safety_mode": LaunchConfiguration("safety_mode"), "rate_hz": 50.0}, sim_time],
        remappings=[("arm_commands", "/arm_controller/commands")],
        output="screen",
    )

    task_planner = LifecycleNode(
        package="task_planner",
        executable="task_planner",
        name="task_planner",
        namespace="",
        parameters=[{"loop": LaunchConfiguration("loop")}, sim_time],
        output="screen",
    )

    configure_planner = RegisterEventHandler(
        OnProcessStart(
            target_action=task_planner,
            on_start=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(task_planner),
                        transition_id=lifecycle_msgs.msg.Transition.TRANSITION_CONFIGURE,
                    )
                )
            ],
        )
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("headless", default_value="false"),
            DeclareLaunchArgument("sim_speed_factor", default_value="1.0"),
            DeclareLaunchArgument("safety_mode", default_value="cbf_force"),
            DeclareLaunchArgument("loop", default_value="false"),
            simulation,
            safety_driver,
            task_planner,
            configure_planner,
        ]
    )
