from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess, TimerAction

def generate_launch_description():

    gps_node = Node(
        package='gps',
        executable='pub_gps', # setup.py의 entry point 입력(ros2 run ~ 이부분)
        name='gps_node',
        output='screen',
        arguments=['--ros-args', '--log-level', 'warn']
    )

    imu_node = Node(
        package='wit_ros2_imu',
        executable='wit_ros2_imu',
        name='imu',
        remappings=[('/wit/imu', '/imu/data')],
        parameters=[
            {'port': '/dev/imu_usb'},
            {'baud': 9600}
        ],
        output="screen"
    )

    yaw_print_node = Node(
        package='wit_ros2_imu',
        executable='print_relative_yaw',
        name='yaw_printer',
        output='screen'
    )

    # Flask 서버 실행 (단순 파이썬 실행)
    flask_server = ExecuteProcess(
        cmd=['python3', '/home/ubuntu/robot_ws/flask_server/main_server_walk.py'],
        output='log'
    )

    # motor_control 노드는 15초 뒤에 실행 (서버가 목적지 입력 받을 시간 확보)
    motor_control_node = TimerAction(
        period=15.0,
        actions=[
            Node(
                package='motor_control',
                executable='motor_control',
                name='motor_control_node',
                output='screen'
            )
        ]
    )

    return LaunchDescription([
        gps_node,
        imu_node,
        #yaw_print_node,
        flask_server,
        motor_control_node,
    ])
