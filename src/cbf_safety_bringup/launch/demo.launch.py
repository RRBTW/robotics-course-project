from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    pkg_share = FindPackageShare("cbf_safety_bringup")

    system = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([pkg_share, "launch", "cbf_system.launch.py"])),
        launch_arguments={
            "headless": LaunchConfiguration("headless"),
            "sim_speed_factor": LaunchConfiguration("sim_speed_factor"),
            "safety_mode": LaunchConfiguration("safety_mode"),
            "loop": LaunchConfiguration("loop"),
        }.items(),
    )

    # Ждём готовности всех 3 контроллеров и /task_planner, затем запускаем маршрут и помеху.
    scenario_runner = ExecuteProcess(
        cmd=[
            "bash",
            "-lc",
            (
                "until [ \"$(ros2 service call /controller_manager/list_controllers "
                "controller_manager_msgs/srv/ListControllers '{}' 2>/dev/null "
                "| grep -o \"state='active'\" | wc -l)\" -ge 3 ]; do sleep 1; done; "
                "until ros2 lifecycle get /task_planner 2>/dev/null | grep -q 'inactive'; do sleep 0.5; done; "
                "ros2 lifecycle set /task_planner activate; "
                "sleep 2; "
                "ros2 action send_goal /human_controller/follow_joint_trajectory "
                "control_msgs/action/FollowJointTrajectory "
                "\"{trajectory: {joint_names: [human_x, human_y, human_z], points: ["
                "{positions: [0.44, -0.06, 0.44], time_from_start: {sec: 2, nanosec: 0}}, "
                "{positions: [0.44, 0.16, 0.46], time_from_start: {sec: 5, nanosec: 0}}, "
                "{positions: [0.46, 0.0, 0.34], time_from_start: {sec: 8, nanosec: 0}}, "
                "{positions: [0.75, 0.0, 0.45], time_from_start: {sec: 11, nanosec: 0}}"
                "]}}\""
            ),
        ],
        output="screen",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("headless", default_value="false"),
            DeclareLaunchArgument("sim_speed_factor", default_value="1.0"),
            DeclareLaunchArgument("safety_mode", default_value="cbf_force"),
            DeclareLaunchArgument("loop", default_value="true"),
            system,
            scenario_runner,
        ]
    )
