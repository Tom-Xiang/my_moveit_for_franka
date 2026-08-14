import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("moveit_resources_panda").to_dict()

    # 轨迹 CSV 输出目录 (默认 ~/ws_moveit/trajectories)
    traj_dir = LaunchConfiguration(
        "trajectory_output_dir",
        default=os.path.expanduser("~/ws_moveit/trajectories"),
    )
    declare_traj_dir = DeclareLaunchArgument(
        "trajectory_output_dir",
        default_value=os.path.expanduser("~/ws_moveit/trajectories"),
        description="Directory to save trajectory CSV files",
    )

    # 是否生成 CSV (默认 true)
    generate_csv = LaunchConfiguration("generate_csv", default="true")
    declare_generate_csv = DeclareLaunchArgument(
        "generate_csv",
        default_value="true",
        description="Whether to generate trajectory CSV files (true/false)",
    )

    grasp_rotate_advance_demo = Node(
        package="mtc_tutorial",
        executable="mtc_grasp_rotate_advance",
        output="screen",
        parameters=[
            moveit_config,
            {"trajectory_output_dir": traj_dir},
            {"generate_csv": generate_csv},
        ],
    )

    return LaunchDescription([declare_traj_dir, declare_generate_csv, grasp_rotate_advance_demo])
