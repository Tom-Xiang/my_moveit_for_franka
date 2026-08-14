from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("moveit_resources_panda").to_dict()

    node = Node(
        package="mtc_tutorial",
        executable="mtc_grasp_rotate_advance_step",
        output="screen",
        parameters=[moveit_config],
    )

    return LaunchDescription([node])
