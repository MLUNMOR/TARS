from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction, ExecuteProcess, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import os


def load_urdf_file(pkg_share_path, filename):
    """Load URDF file content."""
    urdf_path = os.path.join(pkg_share_path, 'urdf', filename)
    with open(urdf_path, 'r') as f:
        return f.read()


def generate_launch_description():
    pkg_leader = FindPackageShare('leader')
    pkg_ros_gz_sim = FindPackageShare('ros_gz_sim')

    # Get package share path for reading URDF files (install space)
    pkg_share_path = pkg_leader.find('leader')

    # Load URDF contents at launch configuration time
    stripped_urdf = load_urdf_file(pkg_share_path, 'ugv_stripped.urdf')
    full_urdf = load_urdf_file(pkg_share_path, 'ugv.urdf')

    # Resolved paths for ExecuteProcess
    full_urdf_path = os.path.join(pkg_share_path, 'urdf', 'ugv.urdf')

    print(f'Loaded stripped URDF, length: {len(stripped_urdf)}')
    print(f'Loaded full URDF, length: {len(full_urdf)}')

    # Argumentos
    world_arg = DeclareLaunchArgument(
        'world',
        default_value='',
        description='Gazebo world file (empty for default)'
    )
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    # Set GZ_SIM_RESOURCE_PATH for mesh loading (package:// URIs)
    set_gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.path.join(pkg_share_path, '..')
    )

    # 1. Gazebo
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py'])
        ]),
        launch_arguments={
            'gz_args': [PathJoinSubstitution([pkg_leader, 'worlds', 'ugv_world.sdf']), ' -r -v 4']
        }.items()
    )

    # 2. Publish full URDF to /robot_description_nonexistent topic for controller_manager
    # This satisfies controller_manager's wait for topic data (remapped from /robot_description)
    # Gazebo plugin reads robot_description_full from ROS parameter server
    publish_urdf_script = os.path.join(pkg_share_path, '..', '..', 'lib', 'leader', 'publish_urdf')
    publish_full_urdf = ExecuteProcess(
        cmd=[
            publish_urdf_script, full_urdf_path, '/robot_description_nonexistent'
        ],
        output='screen',
        shell=False
    )

    # 3. Robot description (stripped URDF for robot_state_publisher) - delayed and remapped
    # Remap /robot_description to /robot_description_stripped to avoid overwriting the full URDF
    robot_state_publisher = TimerAction(
        period=1.0,
        actions=[
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                name='robot_state_publisher',
                output='screen',
                parameters=[{
                    'robot_description': stripped_urdf,
                    'use_sim_time': True,
                    'publish_robot_description': False
                }],
                remappings=[
                    ('robot_description', 'robot_description_stripped')
                ]
            )
        ]
    )

    # 4. Spawn robot en Gazebo using full URDF file
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'tactical_ugv',
            '-file', full_urdf_path,
            '-z', '0.15'
        ],
        output='screen'
    )

    # 5. Controller manager - pass full URDF as robot_description parameter
    # This allows controller_manager to find the ros2_control tag and load the hardware plugin
    # Also provide robot_description_full for the Gazebo plugin (configured via robot_param_name)
    # Remap robot_description topic to non-existent topic to avoid subscription to stripped URDF
    controller_manager = Node(
        package='controller_manager',
        executable='ros2_control_node',
        name='controller_manager',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_description': full_urdf,
            'robot_description_full': full_urdf,
        }, PathJoinSubstitution([pkg_leader, 'config', 'ugv_controllers.yaml'])],
        remappings=[
            ('/robot_description', '/robot_description_nonexistent')
        ],
    )

    # 6. Controller spawners - delayed to allow controller_manager to initialize
    jsb_spawner = TimerAction(
        period=3.0,
        actions=[
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
                output='screen',
                parameters=[{'use_sim_time': True}]
            )
        ]
    )

    velocity_spawner = TimerAction(
        period=3.0,
        actions=[
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=['velocity_controller', '--controller-manager', '/controller_manager'],
                output='screen',
                parameters=[{'use_sim_time': True}]
            )
        ]
    )

    # 7. Bridge Gazebo <-> ROS
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/velocity_controller/commands@geometry_msgs/msg/TwistStamped]gz.msgs.Twist',
            '/ground_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        ],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    # 8. RViz
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', PathJoinSubstitution([pkg_leader, 'rviz', 'view_robot.rviz'])],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    return LaunchDescription([
        world_arg,
        set_gz_resource_path,
        gz_sim,
        publish_full_urdf,
        robot_state_publisher,
        spawn,
        controller_manager,
        jsb_spawner,
        velocity_spawner,
        bridge,
        rviz,
    ])