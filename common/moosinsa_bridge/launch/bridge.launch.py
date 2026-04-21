import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = get_package_share_directory('moosinsa_bridge')
    
    config_path = os.path.join(pkg_share, 'config', 'bridge_config.yaml')
    
    bridge_node = Node(
        package='domain_bridge',
        executable='domain_bridge',
        name='moosinsa_domain_bridge',
        arguments=[config_path],
        output='screen'
    )
    
    # Static transforms to link each robot's odom/base to a common 'map' frame for RViz visualization.
    # Note: If Nav2 or SLAM is running on the robots and publishing 'map' -> '.../odom', 
    # these static transforms should be removed or commented out.
    static_tfs = []
    robot_offsets = {
        'sshopy_1/odom': [0.0, 0.0],
        'sshopy_2/odom': [2.0, 0.0],
        'sshopy_3/odom': [-2.0, 0.0],
        'frontjet/base_link': [0.0, 2.0],
        'warejet/base_link': [0.0, -2.0],
    }
    
    for frame, offset in robot_offsets.items():
        static_tfs.append(
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name=f"static_tf_map_to_{frame.replace('/', '_')}",
                arguments=[str(offset[0]), str(offset[1]), '0', '0', '0', '0', 'map', frame]
            )
        )
    
    return LaunchDescription([bridge_node] + static_tfs)
