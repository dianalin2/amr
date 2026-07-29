from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import SetRemap

def generate_launch_description():
    return LaunchDescription([
        GroupAction(
            actions=[
                SetRemap(src='/tf', dst='/TTB09/tf'),
                SetRemap(src='/tf_static', dst='/TTB09/tf_static'),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource([
                        PathJoinSubstitution([
                            FindPackageShare('nav2_bringup'),
                            'launch',
                            'navigation_launch.py'
                        ]),
                    ]),
                    launch_arguments={
                        'params_file': '/home/ubuntu/amr_ws/src/amr_final_project/config/nav2_params.yaml',
                    }.items(),
                )
            ]
        ),
   ],
)
 