import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def build_arm_actions(pkg, xacro_file, ctrl_file, ns, x, y, z, yaw):
    robot_description = ParameterValue(
        Command([
            FindExecutable(name='xacro'), ' ', xacro_file,
            ' dof:=6',
            ' gain:=1.0',
            ' payload:=0.0',
            ' ctrl_mode:=position',
            ' controllers_file:=', ctrl_file,
            ' enable_detach:=false',
            ' robot_ns:=', ns,
        ]),
        value_type=str,
    )

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=ns,
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
            'frame_prefix': f'{ns}/',
        }],
        output='screen',
    )

    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name=f'{ns}_world_tf',
        arguments=[
            '--x', str(x), '--y', str(y), '--z', str(z),
            '--roll', '0', '--pitch', '0', '--yaw', str(yaw),
            '--frame-id', 'world',
            '--child-frame-id', f'{ns}/world',
        ],
        output='screen',
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        name=f'spawn_{ns}',
        arguments=[
            '-topic', f'/{ns}/robot_description',
            '-name', ns,
            '-x', str(x), '-y', str(y), '-z', str(z),
            '-Y', str(yaw),
        ],
        output='screen',
    )

    jsb = Node(
        package='controller_manager',
        executable='spawner',
        name=f'spawner_jsb_{ns}',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', f'/{ns}/controller_manager',
            '--controller-manager-timeout', '60',
        ],
        output='screen',
    )

    jtc = Node(
        package='controller_manager',
        executable='spawner',
        name=f'spawner_jtc_{ns}',
        arguments=[
            'joint_trajectory_controller',
            '--controller-manager', f'/{ns}/controller_manager',
            '--controller-manager-timeout', '60',
        ],
        output='screen',
    )

    return rsp, static_tf, spawn, jsb, jtc


def launch_setup(context):
    headless = LaunchConfiguration('headless').perform(context).lower() in ('true', '1', 'yes')
    world_arg = LaunchConfiguration('world').perform(context)

    pkg = get_package_share_directory('modular_arm_description')
    world_file = {'mirror': 'dual_arm_mirror_world.sdf', 'coop': 'dual_arm_coop_world.sdf'}.get(world_arg, 'dual_arm_world.sdf')
    world_path = os.path.join(pkg, 'worlds', world_file)
    xacro_file = os.path.join(pkg, 'urdf', 'modular_arm.urdf.xacro')
    ctrl_file = os.path.join(pkg, 'config', 'controllers_dual_6dof.yaml')

    for p in (world_path, xacro_file, ctrl_file):
        if not os.path.isfile(p):
            raise FileNotFoundError(f'Required file not found: {p}')

    gz_args = f'-r -s {world_path}' if headless else f'-r {world_path}'
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args}.items(),
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen',
    )

    rsp_l, tf_l, spawn_l, jsb_l, jtc_l = build_arm_actions(
        pkg, xacro_file, ctrl_file, 'left_arm', 0.0, -0.30, 0.0, 0.0
    )
    rsp_r, tf_r, spawn_r, jsb_r, jtc_r = build_arm_actions(
        pkg, xacro_file, ctrl_file, 'right_arm', 0.0, 0.30, 0.0, 0.0
    )

    return [
        gz, bridge,
        rsp_l, tf_l, rsp_r, tf_r,
        spawn_l,
        RegisterEventHandler(OnProcessExit(target_action=spawn_l, on_exit=[jsb_l])),
        RegisterEventHandler(OnProcessExit(target_action=jsb_l, on_exit=[jtc_l])),
        RegisterEventHandler(OnProcessExit(target_action=jtc_l, on_exit=[spawn_r])),
        RegisterEventHandler(OnProcessExit(target_action=spawn_r, on_exit=[jsb_r])),
        RegisterEventHandler(OnProcessExit(target_action=jsb_r, on_exit=[jtc_r])),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('world', default_value='dual_arm'),
        OpaqueFunction(function=launch_setup),
    ])
