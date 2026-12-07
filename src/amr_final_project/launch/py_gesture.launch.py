from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='amr_final_project',
            namespace='',
            executable='gesture',
            name='gesture_node'
        ),
    ])
 