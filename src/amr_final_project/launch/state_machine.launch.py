from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='amr_final_project',
            namespace='',
            executable='state_machine',
            name='state_machine_node',
            remappings=[
                ('/tf', '/TTB09/tf'),
                ('/tf_static', '/TTB09/tf_static')
            ]
        ),
    ])
 