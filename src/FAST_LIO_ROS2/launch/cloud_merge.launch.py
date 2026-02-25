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
                {'output_frame': 'base_scan'},
                {'lx_voxel_size': 0.03},
            ]
        )
    ])
