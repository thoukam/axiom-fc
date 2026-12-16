import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, SetEnvironmentVariable
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = get_package_share_directory('axiom_ros_bridge')
    bridge_config = os.path.join(pkg_share, 'config', 'bridge.yaml')
    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), '../../../../..'))
    gz_models = os.path.join(repo_root, 'sim', 'models', 'gazebo')
    world_file = os.path.join(repo_root, 'sim', 'worlds', 'axiom_world.sdf')

    return LaunchDescription([
        SetEnvironmentVariable(name='GZ_SIM_RESOURCE_PATH', value=gz_models),

        ExecuteProcess(
            cmd=['gz', 'sim', '-r', world_file],
            output='screen'
        ),

        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            parameters=[{'config_file': bridge_config, 'use_sim_time': True}],
            output='screen'
        ),

        Node(
            package='axiom_ros_bridge',
            executable='axm_bridge_node',
            parameters=[{'use_sim_time': True}],
            output='screen'
        )
    ])