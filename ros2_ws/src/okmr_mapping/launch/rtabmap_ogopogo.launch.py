#!/usr/bin/env python3
"""
RTAB-Map Launch File for Ogopogo AUV - Simplified Version
With better error handling and debugging
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    
    return LaunchDescription([
        
        # Launch arguments
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation time'
        ),
        
        # RGB-D Sync Node - SIMPLIFIED VERSION
        Node(
            package='rtabmap_sync',
            executable='rgbd_sync',
            output='screen',
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'approx_sync': True,  # Changed to True - more forgiving
                'approx_sync_max_interval': 0.1,  # 100ms tolerance
                'queue_size': 30,
            }],
            remappings=[
                ('rgb/image', '/camera1/camera1/image_raw'),
                ('depth/image', '/camera1/camera1/image_depth'),
                ('rgb/camera_info', '/camera1/camera1/camera_info'),
            ],
            namespace='rtabmap'
        ),
        
        # RTAB-Map SLAM Node - SIMPLIFIED VERSION  
        Node(
            package='rtabmap_slam',
            executable='rtabmap',
            output='screen',
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'subscribe_depth': False,
                'subscribe_rgbd': True,
                'subscribe_scan': False,
                'subscribe_odom': False,  # Changed to False - don't require odometry
                'frame_id': 'base_link',
                'map_frame_id': 'map',
                'odom_frame_id': 'odom',
                'publish_tf': True,
                'wait_for_transform': 0.5,  # Increased wait time
                
                # Relaxed parameters for easier startup
                'Mem/IncrementalMemory': 'true',
                'Mem/InitWMWithAllNodes': 'false',
                'RGBD/NeighborLinkRefining': 'false',  # Disabled for simplicity
                'RGBD/ProximityBySpace': 'true',
                'RGBD/LinearUpdate': '0.1',  # Update every 10cm
                'RGBD/AngularUpdate': '0.1',  # Update every 0.1 rad
                'Kp/DetectorStrategy': '6',  # ORB
                'Vis/MinInliers': '10',  # Reduced for easier matches
                
                # Visual odometry (since we're not using external odom)
                'Odom/Strategy': '0',  # Frame-to-Frame
                'OdomF2M/MaxSize': '1000',
            }],
            remappings=[
                ('rgbd_image', 'rtabmap/rgbd_image'),
            ],
            arguments=['--delete_db_on_start'],
            namespace='rtabmap'
        ),
        
        # Visualization
        Node(
            package='rtabmap_viz',
            executable='rtabmap_viz',
            output='screen',
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'subscribe_rgbd': True,
                'subscribe_odom': False,
                'frame_id': 'base_link',
                'wait_for_transform': 0.5,
            }],
            remappings=[
                ('rgbd_image', 'rtabmap/rgbd_image'),
            ],
            namespace='rtabmap'
        ),
    ])