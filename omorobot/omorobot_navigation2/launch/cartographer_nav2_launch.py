import os
from launch_ros.actions import Node
from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import LaunchConfiguration, ThisLaunchFileDir
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription

ROBOT_MODEL = os.getenv('ROBOT_MODEL', 'DONKEYBOTI')

def generate_launch_description():
    navigation_dir = get_package_share_directory('omorobot_navigation2')
    nav2_launch_dir = os.path.join(get_package_share_directory('nav2_bringup'), 'launch')

    # nav2 params (AMCL is not used; map comes from Cartographer live /map topic)
    params_file = LaunchConfiguration(
        'params_file',
        default=os.path.join(navigation_dir, 'param', ROBOT_MODEL + '.yaml')
    )
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    params_file_arg = DeclareLaunchArgument('params_file', default_value=params_file)
    use_sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value=use_sim_time)

    # Launch Cartographer SLAM (provides /map in real-time)
    cartographer_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('omorobot_cartographer'),
                'launch',
                'cartographer_launch.py'
            )
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items()
    )

    # Launch Nav2 with slam=True so it subscribes to /map from Cartographer
    # instead of loading a saved map file via map_server/AMCL.
    navigation_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([nav2_launch_dir, '/bringup_launch.py']),
        launch_arguments={
            'slam': 'True',          # Skip map_server + AMCL; use live /map from Cartographer
            'params_file': params_file,
            'use_sim_time': use_sim_time,
        }.items()
    )

    ld = LaunchDescription()
    ld.add_action(params_file_arg)
    ld.add_action(use_sim_time_arg)
    ld.add_action(cartographer_node)   # Start Cartographer first
    ld.add_action(navigation_node)     # Then start Nav2

    return ld
