import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_desc = get_package_share_directory('coop_cell_description')
    pkg_bringup = get_package_share_directory('coop_bringup')
    pkg_ros_gz = get_package_share_directory('ros_gz_sim')

    default_world = os.path.join(pkg_desc, 'worlds', 'coop_workshop.sdf')
    arm_xacro = os.path.join(pkg_desc, 'urdf', 'coop_arm.urdf.xacro')
    rover_xacro = os.path.join(pkg_desc, 'urdf', 'coop_rover.urdf.xacro')
    cube_xacro = os.path.join(pkg_desc, 'urdf', 'payload_cube.urdf.xacro')
    rviz_cfg = os.path.join(pkg_desc, 'config', 'cell_display.rviz')
    params_file = os.path.join(pkg_bringup, 'config', 'cell_params.yaml')

    # Configurable Launch Arguments
    args = [
        DeclareLaunchArgument('world', default_value=default_world, description='Path to SDF world'),
        DeclareLaunchArgument('gui', default_value='true', description='Launch Gazebo GUI'),
        DeclareLaunchArgument('rviz', default_value='false', description='Launch RViz2'),
        DeclareLaunchArgument('use_sim_time', default_value='true', description='Use Gazebo simulation clock'),
        DeclareLaunchArgument('incoming_quality', default_value='defect',
                              description="Incoming payload quality: 'defect' (red) or 'ok' (green)"),
        DeclareLaunchArgument('run_mission', default_value='true',
                              description='Auto-run collaborative mission orchestrator'),
        DeclareLaunchArgument('kp_pos', default_value='155.0', description='Cartesian proportional stiffness'),
        DeclareLaunchArgument('kd_pos', default_value='19.0', description='Cartesian derivative damping'),
    ]

    gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.path.join(pkg_desc, 'worlds') + ':' + os.path.dirname(pkg_desc),
    )

    # Gazebo Harmonic Simulation
    gz_args = PythonExpression([
        "'-r -v 3 ' + ('-s ' if '", LaunchConfiguration('gui'), "' == 'false' else '') + '",
        LaunchConfiguration('world'), "'"
    ])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_ros_gz, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items(),
    )

    # Robot Descriptions
    arm_xml = Command(['xacro ', arm_xacro])
    rover_xml = Command(['xacro ', rover_xacro])
    arm_description = ParameterValue(arm_xml, value_type=str)
    rover_description = ParameterValue(rover_xml, value_type=str)

    incoming_cube_xml = Command([
        'xacro ', cube_xacro, ' cube_type:=', LaunchConfiguration('incoming_quality')
    ])
    validated_cube_xml = Command([
        'xacro ', cube_xacro, ' cube_type:=validated'
    ])

    # Robot State Publishers + Static world->odom TF
    arm_rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='arm_state_publisher',
        output='screen',
        parameters=[{'robot_description': arm_description, 'use_sim_time': True}],
    )

    rover_rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace='rover',
        name='rover_state_publisher',
        output='screen',
        parameters=[{'robot_description': rover_description, 'use_sim_time': True}],
        remappings=[('/tf', '/tf'), ('/tf_static', '/tf_static')],
    )

    world_to_odom_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='world_to_odom_tf',
        arguments=['0', '0', '0', '0', '0', '0', 'world', 'odom'],
        parameters=[{'use_sim_time': True}],
    )

    # Spawn Entities in Gazebo Harmonic
    spawn_arm = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_coop_arm',
        arguments=['-name', 'coop_arm', '-string', arm_xml],
        output='screen',
    )

    spawn_rover = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_coop_rover',
        arguments=[
            '-name', 'coop_rover',
            '-string', rover_xml,
            '-x', '-2.20', '-y', '-1.50', '-z', '0.0',
        ],
        output='screen',
    )

    spawn_incoming_cube = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_payload_incoming',
        arguments=[
            '-name', 'payload_incoming',
            '-string', incoming_cube_xml,
            '-x', '-2.18', '-y', '-1.50', '-z', '0.302',
        ],
        output='screen',
    )

    spawn_validated_cube = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_payload_validated',
        arguments=[
            '-name', 'payload_validated',
            '-string', validated_cube_xml,
            '-x', '1.45', '-y', '-0.38', '-z', '0.455',
        ],
        output='screen',
    )

    # ROS <-> Gazebo Harmonic Bridge
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/gantry/rgbd/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/gantry/rgbd/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/gantry/rgbd/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/arm/wrist_camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/rover/rgbd/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/rover/rgbd/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/rover/rgbd/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/rover/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/rover/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/rover/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/rover/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            '/rover/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            '/arm/attach_incoming@std_msgs/msg/Empty]gz.msgs.Empty',
            '/arm/detach_incoming@std_msgs/msg/Empty]gz.msgs.Empty',
            '/arm/attach_validated@std_msgs/msg/Empty]gz.msgs.Empty',
            '/arm/detach_validated@std_msgs/msg/Empty]gz.msgs.Empty',
            '/rover/attach_incoming@std_msgs/msg/Empty]gz.msgs.Empty',
            '/rover/detach_incoming@std_msgs/msg/Empty]gz.msgs.Empty',
            '/rover/attach_validated@std_msgs/msg/Empty]gz.msgs.Empty',
            '/rover/detach_validated@std_msgs/msg/Empty]gz.msgs.Empty',
        ],
        remappings=[('/rover/tf', '/tf')],
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    # Sequential Controller Spawners (Effort Controller!)
    spawn_jsb = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    spawn_effort = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['effort_controller', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    # Application Nodes
    arm_effort_node = Node(
        package='coop_arm_control',
        executable='cartesian_effort_controller_node',
        name='cartesian_effort_controller_node',
        output='screen',
        parameters=[
            params_file,
            {
                'kp_pos': ParameterValue(LaunchConfiguration('kp_pos'), value_type=float),
                'kd_pos': ParameterValue(LaunchConfiguration('kd_pos'), value_type=float),
            },
        ],
    )

    vision_node = Node(
        package='coop_vision',
        executable='markerless_vision_node.py',
        name='markerless_vision_node',
        output='screen',
        parameters=[params_file],
    )

    rover_nav_node = Node(
        package='coop_rover_nav',
        executable='vision_nav_node.py',
        name='vision_nav_node',
        output='screen',
        parameters=[params_file],
    )

    orchestrator_node = Node(
        package='coop_orchestrator',
        executable='mission_orchestrator_node.py',
        name='mission_orchestrator_node',
        output='screen',
        parameters=[params_file],
        condition=IfCondition(LaunchConfiguration('run_mission')),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_cfg],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    load_jsb = RegisterEventHandler(
        OnProcessExit(target_action=spawn_arm, on_exit=[spawn_jsb])
    )
    load_effort = RegisterEventHandler(
        OnProcessExit(target_action=spawn_jsb, on_exit=[spawn_effort])
    )
    start_arm_ctrl = RegisterEventHandler(
        OnProcessExit(target_action=spawn_effort, on_exit=[arm_effort_node])
    )

    init_detachable_joints = TimerAction(
        period=2.5,
        actions=[
            ExecuteProcess(cmd=['ros2', 'topic', 'pub', '--once', '/arm/detach_incoming', 'std_msgs/msg/Empty', '{}'], output='screen'),
            ExecuteProcess(cmd=['ros2', 'topic', 'pub', '--once', '/arm/detach_validated', 'std_msgs/msg/Empty', '{}'], output='screen'),
            ExecuteProcess(cmd=['ros2', 'topic', 'pub', '--once', '/rover/detach_validated', 'std_msgs/msg/Empty', '{}'], output='screen'),
            ExecuteProcess(cmd=['ros2', 'topic', 'pub', '--once', '/rover/attach_incoming', 'std_msgs/msg/Empty', '{}'], output='screen'),
        ],
    )

    return LaunchDescription(
        args
        + [
            gz_resource_path,
            gazebo,
            arm_rsp,
            rover_rsp,
            world_to_odom_tf,
            spawn_arm,
            spawn_rover,
            spawn_incoming_cube,
            spawn_validated_cube,
            bridge,
            load_jsb,
            load_effort,
            start_arm_ctrl,
            init_detachable_joints,
            vision_node,
            rover_nav_node,
            orchestrator_node,
            rviz_node,
        ]
    )
