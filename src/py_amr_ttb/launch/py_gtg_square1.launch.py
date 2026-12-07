from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='py_amr_ttb',
            namespace='',
            executable='gtg_square1',
            name='gtg_square1_node'
        ),
    ])
 