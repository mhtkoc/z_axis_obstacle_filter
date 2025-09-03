from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='z_axis_obstacle_filter',
            executable='z_filter_node',
            name='z_filter_node',
            remappings=[
                # Remap the default '/chatter' topic to '/conversation'
                # This must match the talker's remapping to receive messages
                ('/stereo_node/points', '/oak/points'),
            ],
            output='screen'
        )
    ])
