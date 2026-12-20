import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression, TextSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('laterite_rover')
    xacro_file = os.path.join(pkg, 'urdf', 'laterite_rover.urdf.xacro')

    world = LaunchConfiguration('world')
    rviz = LaunchConfiguration('rviz')
    x, y, z = LaunchConfiguration('x'), LaunchConfiguration('y'), LaunchConfiguration('z')
    yaw = LaunchConfiguration('yaw')

    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    # lets Gazebo find package://laterite_rover/meshes/... and model://rough_laterite_field
    resource_path = AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(pkg))
    model_path = AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(pkg, 'models'))

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        # headless:=true -> physics server only, no window (Jetson over SSH)
        launch_arguments=[('gz_args', [TextSubstitution(text='-r -v 3 '),
                                       PythonExpression(["'-s --headless-rendering ' if '", LaunchConfiguration('headless'), "' == 'true' else ''"]),
                                       world]),
                          ('on_exit_shutdown', 'true')])

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen')

    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-topic', 'robot_description', '-name', 'laterite_rover',
                   '-x', x, '-y', y, '-z', z, '-Y', yaw])

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                   '/laterite_imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
                   '/keyboard/keypress@std_msgs/msg/Int32[gz.msgs.Int32'])

    jsb_spawner = Node(
        package='controller_manager', executable='spawner',
        arguments=['joint_state_broadcaster'], output='screen')

    drive_spawner = Node(
        package='controller_manager', executable='spawner',
        arguments=['laterite_drive_controller'], output='screen')

    # arm + gripper controllers start together after the drive controller
    arm_spawner = Node(
        package='controller_manager', executable='spawner',
        arguments=['laterite_arm_controller', 'laterite_gripper_controller'], output='screen')

    # wheel dust: turns the rover's dust emitters up/down from wheel speed and skidding
    dust_node = Node(
        package='laterite_rover', executable='laterite_dust.py', name='laterite_dust',
        condition=IfCondition(LaunchConfiguration('dust')),
        parameters=[{'use_sim_time': True, 'model': 'laterite_rover'}], output='screen')

    # keyboard driving from the Gazebo window (Gazebo menu -> Key Publisher)
    keys_node = Node(
        package='laterite_rover', executable='laterite_keys.py', name='laterite_keys',
        condition=IfCondition(LaunchConfiguration('keys')),
        parameters=[{'use_sim_time': False}], output='screen')

    rviz_node = Node(
        package='rviz2', executable='rviz2', condition=IfCondition(rviz),
        parameters=[{'use_sim_time': True}], output='screen')

    return LaunchDescription([
        # rough rocky field (default). Others in <share>/worlds/:
        #   rough_laterite_field_lite.sdf (fewer loose rocks, for the Jetson), flat_test_ground.sdf
        DeclareLaunchArgument('world', default_value=os.path.join(pkg, 'worlds', 'rough_laterite_field_lite.sdf')),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='true = no Gazebo window (Jetson / SSH)'),
        DeclareLaunchArgument('dust', default_value='false', description='wheel dust on/off'),
        DeclareLaunchArgument('keys', default_value='true', description='keyboard driving in the Gazebo window'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.05'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        resource_path,
        model_path,
        gazebo,
        robot_state_publisher,
        bridge,
        spawn,
        # start controllers only after the robot exists in Gazebo
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb_spawner])),
        RegisterEventHandler(OnProcessExit(target_action=jsb_spawner, on_exit=[drive_spawner])),
        RegisterEventHandler(OnProcessExit(target_action=drive_spawner, on_exit=[arm_spawner, dust_node, keys_node])),
        rviz_node,
    ])
