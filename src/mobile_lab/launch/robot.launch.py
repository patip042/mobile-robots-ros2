from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


PACKAGE = 'mobile_lab_description'
# Numer stanowiska, model Xacro, prefiks adaptera, kontroler napędu.
ROBOTS = {
    'diff': (1, 'diff_drive', 'joint_state', 'wheel_velocity_controller'),
    'skid': (2, 'skid_steer', 'skid_steer', 'skid_steer_wheel_velocity_controller'),
    'ackermann': (3, 'ackermann', 'ackermann', 'ackermann_wheel_velocity_controller'),
    'swerve': (4, 'swerve_drive', 'swerve_drive', 'swerve_wheel_velocity_controller'),
    'mecanum': (5, 'mecanum_drive', 'mecanum', 'mecanum_wheel_velocity_controller'),
}


def spawner(controller):
    return Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=[controller, '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', '60']
    )


def start_robot(context):
    robot = LaunchConfiguration('robot').perform(context)
    station, model, adapter, drive = ROBOTS[robot]
    steering = station in (3, 4)
    directory = Path(get_package_share_directory(PACKAGE))
    xacro = directory / 'urdf' / f'{model}.urdf.xacro'
    world = directory / 'worlds' / 'empty.sdf'
    rviz = directory / 'rviz' / f'{robot}.rviz'
    gazebo = Path(get_package_share_directory('ros_gz_sim')) / 'launch' / 'gz_sim.launch.py'
    prefix = f'{robot}_' if station in (4, 5) else ''
    clock = {'use_sim_time': True}

    # Wstawienie modelu do świata Gazebo.
    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        name='spawn_mobile_lab_' + (robot if prefix else 'robot'),
        arguments=['-name', f'mobile_lab_{model}', '-topic', '/robot_description',
                   '-x', '0.0', '-y', '0.0', '-z', '0.05']
    )

    # Aktywacja kontrolerów po wstawieniu modelu.
    def start_controllers(event, context):
        if event.returncode != 0:
            raise RuntimeError(f'Nie udało się wstawić modelu {model}: {event.returncode}')
        controllers = ['joint_state_broadcaster', drive]
        if steering:
            controllers.append(f'{robot}_steering_position_controller')
        return [spawner(name) for name in controllers]

    # Parametry adaptera sterowania.
    params = dict(clock, command_timeout=0.5)
    if steering:
        params['steering_limit'] = 1.58
    if station == 4:
        params['wheel_velocity_limit'] = 7.88

    # Mosty komunikacyjne Gazebo–ROS 2.
    topics = [
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/ground_truth/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        '/ground_truth/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
    ]
    if station in (1, 2):
        topics.append('/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan')

    if station == 1:
        topics.append('/imu@sensor_msgs/msg/Imu[gz.msgs.IMU')

    return [
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name=prefix + 'robot_state_publisher', output='screen',
            parameters=[clock, {'robot_description': ParameterValue(
                Command(['xacro ', str(xacro)]), value_type=str)}]
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo)),
            launch_arguments={'gz_args': f'-r {world}'}.items()
        ),
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=start_controllers)),
        spawn,
        Node(
            package=PACKAGE, executable='wheel_command_validator.py', output='screen',
            parameters=[{'station': station}]
        ),
        Node(
            package=PACKAGE, executable=f'{adapter}_command_adapter.py', output='screen',
            parameters=[params]
        ),
        Node(
            package='ros_gz_bridge', executable='parameter_bridge', output='screen',
            name=prefix + 'ros_gz_bridge', arguments=topics,
            remappings=[('/ground_truth/tf', '/tf')]
        ),
        Node(
            package='rviz2', executable='rviz2', output='screen',
            name=prefix + 'rviz' if prefix else 'rviz2',
            arguments=['-d', str(rviz)], parameters=[clock]
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', choices=list(ROBOTS), description='Model robota S1–S5'),
        OpaqueFunction(function=start_robot),
    ])
