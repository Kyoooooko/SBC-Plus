from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='sbc_plus_frontend', executable='frontend_node', name='sbc_frontend', output='screen', parameters=[{'is_uav': 0}]),
        Node(package='sbc_plus_retrieval', executable='retrieval_node', name='sbc_retrieval', output='screen'),
        Node(package='sbc_plus_matcher', executable='matcher_node', name='sbc_matcher', output='screen'),
        Node(package='sbc_plus_backend', executable='backend_node', name='sbc_backend', output='screen'),
    ])