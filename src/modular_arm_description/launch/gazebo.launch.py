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
    headless = LaunchConfiguration('headless').perform(context).lower() in ('true', '1', 'yes')
    gz_args = '-r -s empty.sdf' if headless else '-r empty.sdf'

    pkg = get_package_share_directory('modular_arm_description')
    xacro_file = os.path.join(pkg, 'urdf', 'modular_arm.urdf.xacro')
    ctrl_name = f'controllers_{dof}dof_effort.yaml' if ctrl_mode == 'effort' else f'controllers_{dof}dof.yaml'
    ctrl = os.path.join(pkg, 'config', ctrl_name)
    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', xacro_file,
                 ' dof:=', dof, ' gain:=', gain, ' payload:=', payload,
                 ' ctrl_mode:=', ctrl_mode, ' controllers_file:=', ctrl]), value_type=str)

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
        DeclareLaunchArgument('dof', default_value='4'),
        DeclareLaunchArgument('gain', default_value='1.0'),
        DeclareLaunchArgument('payload', default_value='0.0'),
        DeclareLaunchArgument('ctrl_mode', default_value='position'),
        DeclareLaunchArgument('headless', default_value='true'),
        OpaqueFunction(function=launch_setup),
    ])
