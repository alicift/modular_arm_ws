import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_setup(context):
    dof = LaunchConfiguration('dof').perform(context)
    gain = LaunchConfiguration('gain').perform(context)
    payload = LaunchConfiguration('payload').perform(context)
    ctrl_mode = LaunchConfiguration('ctrl_mode').perform(context)
    world_arg = LaunchConfiguration('world').perform(context)
    headless = LaunchConfiguration('headless').perform(context).lower() in ('true', '1', 'yes')
    use_detach = LaunchConfiguration('use_detach').perform(context).lower() in ('true', '1', 'yes')

    pkg = get_package_share_directory('modular_arm_description')
    if world_arg == 'pick_place':
        world_path = os.path.join(pkg, 'worlds', 'pick_place_world.sdf')
        if not os.path.isfile(world_path):
            raise FileNotFoundError(f'World file not found: {world_path}')
    else:
        world_path = 'empty.sdf'

    gz_args = f'-r -s {world_path}' if headless else f'-r {world_path}'

    xacro_file = os.path.join(pkg, 'urdf', 'modular_arm.urdf.xacro')
    ctrl_name = f'controllers_{dof}dof_effort.yaml' if ctrl_mode == 'effort' else f'controllers_{dof}dof.yaml'
    ctrl = os.path.join(pkg, 'config', ctrl_name)
    if not os.path.isfile(ctrl):
        raise FileNotFoundError(
            f'Controller config not found for dof={dof}, ctrl_mode={ctrl_mode}: {ctrl}'
        )
    enable_detach = (
        'true'
        if (use_detach and int(dof) >= 6 and world_arg == 'pick_place' and ctrl_mode == 'position')
        else 'false'
    )
    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', xacro_file,
                 ' dof:=', dof, ' gain:=', gain, ' payload:=', payload,
                 ' ctrl_mode:=', ctrl_mode, ' controllers_file:=', ctrl,
                 ' enable_detach:=', enable_detach]), value_type=str)

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args}.items())

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-topic', 'robot_description', '-name', 'modular_arm'])

    jsb = Node(package='controller_manager', executable='spawner',
               arguments=['joint_state_broadcaster', '--controller-manager-timeout', '60'])
    jtc = Node(package='controller_manager', executable='spawner',
               arguments=['joint_trajectory_controller', '--controller-manager-timeout', '60'])

    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                  arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'])

    return [
        gz, bridge, rsp, spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[jtc])),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('dof', default_value='6'),
        DeclareLaunchArgument('gain', default_value='1.0'),
        DeclareLaunchArgument('payload', default_value='0.0'),
        DeclareLaunchArgument('ctrl_mode', default_value='position'),
        DeclareLaunchArgument('world', default_value='pick_place'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('use_detach', default_value='false'),
        OpaqueFunction(function=launch_setup),
    ])
