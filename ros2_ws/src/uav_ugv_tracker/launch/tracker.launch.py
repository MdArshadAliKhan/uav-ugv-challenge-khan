from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():

    tracking_tolerance = LaunchConfiguration('tracking_tolerance')
    hover_altitude = LaunchConfiguration('hover_altitude')

    return LaunchDescription([

        DeclareLaunchArgument(
            'tracking_tolerance',
            default_value='2.0',
            description='Horizontal UAV-to-UGV tracking tolerance in metres'
        ),

        DeclareLaunchArgument(
            'hover_altitude',
            default_value='5.0',
            description='UAV hover altitude in metres'
        ),

        Node(
            package='uav_ugv_tracker',
            executable='tracker',
            name='uav_ugv_tracker',
            output='screen',
            parameters=[{
                'tracking_tolerance': tracking_tolerance,
                'hover_altitude': hover_altitude
            }]
        )
    ])
