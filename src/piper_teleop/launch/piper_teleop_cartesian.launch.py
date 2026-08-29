from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    can_port_arg = DeclareLaunchArgument(
        'can_port',
        default_value='can0',
        description='CAN port for the robot arm'
    )

    auto_enable_arg = DeclareLaunchArgument(
        'auto_enable',
        default_value='true',
        description='Enable robot arm automatically'
    )

    gripper_exist_arg = DeclareLaunchArgument(
        'gripper_exist',
        default_value='true',
        description='If the gripper exists'
    )

    gripper_val_mutiple_arg = DeclareLaunchArgument(
        'gripper_val_mutiple',
        default_value='2',
        description='Gripper value multiplier'
    )

    # Nodo principal del brazo
    piper_ctrl_node = Node(
        package='piper',
        executable='piper_single_ctrl',
        name='piper_ctrl_single_node',
        output='screen',
        parameters=[
            {'can_port': LaunchConfiguration('can_port')},
            {'auto_enable': LaunchConfiguration('auto_enable')},
            {'gripper_exist': LaunchConfiguration('gripper_exist')},
            {'gripper_val_mutiple': LaunchConfiguration('gripper_val_mutiple')}
        ],
        # sin remappings para no interferir con /pos_cmd
    )

    # Nodo del teleop cartesiano
    teleop_cartesian_node = Node(
        package='piper_teleop',
        executable='teleop_piper_cartesian',
        name='piper_teleop_cartesian',
        output='screen'
    )

    return LaunchDescription([
        can_port_arg,
        auto_enable_arg,
        gripper_exist_arg,
        gripper_val_mutiple_arg,
        piper_ctrl_node,
        teleop_cartesian_node
    ])
