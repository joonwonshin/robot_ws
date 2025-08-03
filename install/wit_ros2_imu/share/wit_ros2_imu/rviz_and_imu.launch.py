from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    imu_node = Node(
        package='wit_ros2_imu',
        #node_executable='wit_ros2_imu',
        executable='wit_ros2_imu',
        #node_name='imu',
        name='imu',
        remappings=[('/wit/imu', '/imu/data')],
        parameters=[{'port': '/dev/imu_usb'},
                    {"baud": 9600}],
        output="screen"

    )

    rviz_display_node = Node(
        package='rviz2',
        #node_executable="rviz2",
        executable="rviz2",
        output="screen"
    )

    yaw_print_node = Node(
        package='wit_ros2_imu',
        executable='print_relative_yaw',
        name='yaw_printer',
        output='screen'
    )

    return LaunchDescription(
        [
            imu_node,
            yaw_print_node,
            #rviz_display_node
        ]
    )