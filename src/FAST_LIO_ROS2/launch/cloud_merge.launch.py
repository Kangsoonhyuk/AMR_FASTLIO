from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='fast_lio',
            executable='cloud_merge_node',
            name='cloud_merge_node',
            output='screen',
            parameters=[
                {'pacecat_yaw_deg': 90.0},   # Change to -90.0 if direction is wrong
                {'target_frame': 'camera_init'},
                {'pacecat_frame': 'base_link'},
            ]
        )
    ])
