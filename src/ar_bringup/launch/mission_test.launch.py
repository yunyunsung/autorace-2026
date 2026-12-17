"""미션 하나만 시험: 스위치 + 가짜 미션 상태 (+ 템플릿 노드).

ros2 launch ar_bringup mission_test.launch.py mission:=7
ros2 launch ar_bringup mission_test.launch.py mission:=3 template:=true mission_name:=pedestrian
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('ar_bringup')
    mission = LaunchConfiguration('mission')
    return LaunchDescription([
        DeclareLaunchArgument('mission', description='시험할 미션 번호 (1~8)'),
        DeclareLaunchArgument('template', default_value='false'),
        DeclareLaunchArgument('mission_name', default_value='bump'),
        Node(package='ar_cmd_switch', executable='cmd_switch_node', name='cmd_switch',
             output='screen',
             parameters=[PathJoinSubstitution([share, 'config', 'cmd_switch.yaml'])]),
        Node(package='ar_bringup', executable='fake_mission_state.py', name='fake_mission_state',
             output='screen', arguments=[mission]),
        Node(package='ar_mission_template', executable='template_mission_node',
             name='template_mission', output='screen',
             condition=IfCondition(LaunchConfiguration('template')),
             parameters=[{'mission_id': mission,
                          'mission_name': LaunchConfiguration('mission_name')}]),
    ])
