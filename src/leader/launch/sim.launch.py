import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_leader = FindPackageShare('leader')
    pkg_ros_gz_sim = FindPackageShare('ros_gz_sim')

    # Ruta base para que Gazebo resuelva los URIs package://leader/...
    share_dir = os.path.dirname(get_package_share_directory('leader'))
    existing_gz_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    gz_resource_path = (
        f'{share_dir}:{existing_gz_path}' if existing_gz_path else share_dir
    )

    set_gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=gz_resource_path,
    )

    # Procesar ugv.urdf.xacro directamente (igual que en view_robot.launch.py)
    urdf_file = PathJoinSubstitution([pkg_leader, 'urdf', 'ugv.urdf.xacro'])
    robot_description = {
        'robot_description': ParameterValue(
            Command(['xacro ', urdf_file]), value_type=str
        )
    }

    # 1. Gazebo Sim
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py'])
        ]),
        launch_arguments={
            'gz_args': [
                PathJoinSubstitution([pkg_leader, 'worlds', 'ugv_world.sdf']),
                ' -r',
            ]
        }.items(),
    )

    # 2. Robot State Publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[robot_description, {'use_sim_time': True}],
    )

    # 3. Insertar el robot en Gazebo desde /robot_description
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'tactical_ugv',
            '-topic', 'robot_description',
            '-z', '0.05',
        ],
        output='screen',
    )

    # 4. Bridge Gazebo <-> ROS 2 (reloj de simulación y ground truth)
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/ground_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        ],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    # 5. Controladores (se cargan en cuanto termina el spawn en Gazebo)
    jsb_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager',
        ],
        output='screen',
    )

    diff_drive_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'diff_drive_controller',
            '--controller-manager', '/controller_manager',
        ],
        output='screen',
    )

    load_controllers = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn,
            on_exit=[jsb_spawner, diff_drive_spawner],
        )
    )

    # 6. RViz2 con la configuración de simulación
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=[
            '-d', PathJoinSubstitution([pkg_leader, 'rviz', 'ugv_sim.rviz'])
        ],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        set_gz_resource_path,
        gz_sim,
        robot_state_publisher,
        spawn,
        bridge,
        load_controllers,
        rviz,
    ])