from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='amr_final_project',
            namespace='',
            executable='gesture',
            name='gesture_node',
            parameters=[
                {"model_path": "/home/ubuntu/amr_ws/src/amr_final_project/models/hand_landmarker.task"},
                {"image_topic": "/TTB09/oakd/rgb/preview/image_raw"}
            ]
        ),
    ])
 