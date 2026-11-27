"""Launch Gazebo with the wheel kinematics, odometry, and ground-truth bridge."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('roomba_gazebo')
    world = LaunchConfiguration('world')
    gui = LaunchConfiguration('gui')

    declare_args = [
        DeclareLaunchArgument(
            'world',
            default_value=PathJoinSubstitution([pkg_share, 'worlds', 'salon.sdf']),
            description='Gazebo world file'),
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            choices=['true', 'false'],
            description='Open the Gazebo GUI'),
    ]

    robot_description = ParameterValue(
        Command(['xacro ', PathJoinSubstitution([pkg_share, 'urdf', 'roomba.urdf.xacro'])]),
        value_type=str)

    gazebo = IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py']),
        launch_arguments={
            'gz_args': [
                world, ' -r -v 1',
                PythonExpression(["'' if '", gui, "' == 'true' else ' -s'"]),
            ],
            'on_exit_shutdown': 'true',
        }.items())

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen')

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'roomba', '-z', '0.01'],
        output='screen')

    controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            'wheel_controller',
            'side_brush_controller',
        ],
        output='screen')

    start_controllers = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot,
            on_exit=[TimerAction(period=2.0, actions=[controller_spawner])]))

    parameters_file = PathJoinSubstitution([pkg_share, 'config', 'params_file.yaml'])
    kinematics_node = Node(
        package='roomba_gazebo',
        executable='kinematics',
        name='kinematics_node',
        parameters=[parameters_file],
        output='screen')

    odometry_node = Node(
        package='roomba_gazebo',
        executable='odometry',
        name='odometry_node',
        parameters=[parameters_file],
        output='screen')

    evaluation_node = Node(
        package='roomba_gazebo',
        executable='evaluation',
        name='evaluation_node',
        parameters=[{'use_sim_time': True}],
        output='screen')

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen')

    ground_truth_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/ground_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry'],
        output='screen')

    return LaunchDescription(declare_args + [
        gazebo,
        robot_state_publisher,
        spawn_robot,
        start_controllers,
        kinematics_node,
        odometry_node,
        evaluation_node,
        clock_bridge,
        ground_truth_bridge,
    ])