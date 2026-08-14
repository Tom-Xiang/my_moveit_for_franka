from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("moveit_resources_panda").to_dict()

    # MTC Cartesian Move Demo node
    # 笛卡尔空间同步直线运动：从当前真实位姿出发，在空间中
    # 100% 同步线性插补移动到目标位姿 (0.5, 0.0, 0.4)，
    # 末端姿态为爪子朝正前方(X+)且保持水平
    cartesian_move_demo = Node(
        package="mtc_tutorial",
        executable="mtc_cartesian_move",
        output="screen",
        parameters=[
            moveit_config,
        ],
    )

    return LaunchDescription([cartesian_move_demo])
