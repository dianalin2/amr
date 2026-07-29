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
                SetRemap(src='/rtabmap/map', dst='/map'),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource([
                        PathJoinSubstitution([
                            FindPackageShare('rtabmap_launch'),
                            'launch',
                            'rtabmap.launch.py'
                        ]),
                    ]),
                    launch_arguments={
                        'rtabmap_args': '--delete_db_on_start --Reg/Force3DoF true --Rtabmap/TimeThr 0',
                        'subscribe_depth': 'false',
                        'subscribe_rgb': 'true',
                        'subscribe_scan': 'true',
                        'approx_sync': 'true',
                        'frame_id': 'base_link',
                        'odom_topic': '/TTB09/odom',
                        'scan_topic': '/TTB09/scan',
                        'rgb_topic': '/TTB09/oakd/rgb/preview/image_raw',
                        'camera_info_topic': '/TTB09/oakd/rgb/preview/camera_info',
                        'use_sim_time': 'false',
                        'depth': 'false',
                        'visual_odometry': 'false',
                        'sync_queue_size': '100',
                        'topic_queue_size': '100',
                    }.items(),
                )
            ]
        ),
   ],
)
 