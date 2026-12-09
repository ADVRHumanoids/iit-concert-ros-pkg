import os
import subprocess
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from concert_common.sensors import SENSOR_ARGS, robot_sensors, driver_nodes


def generate_launch_description():
    share = get_package_share_directory('concert_mujoco')

    args = [
        DeclareLaunchArgument('xbot2', default_value='true'),
        DeclareLaunchArgument('xbot2_gui', default_value='true'),
        DeclareLaunchArgument('xbot2_config', default_value=os.path.join(share, 'config', 'xbot2_basic.yaml')),
        DeclareLaunchArgument('modular_description', default_value=os.path.join(get_package_share_directory('concert_examples'), 'concert_example.py')),
        DeclareLaunchArgument('world', default_value=os.path.join(share, 'world', 'world.xml')),
        DeclareLaunchArgument('spawn_z', default_value='1.0'),
        DeclareLaunchArgument('imu', default_value='true'),
        DeclareLaunchArgument('velodyne', default_value='false'),
        DeclareLaunchArgument('realsense', default_value='false'),
        DeclareLaunchArgument('ultrasound', default_value='false'),
        DeclareLaunchArgument('drill_camera', default_value='false'),
        DeclareLaunchArgument('headless', default_value='false'),
        # e.g. tcp://127.0.0.1:5555 enables xbot2_mujoco's mjctl (disturbances, contact parameters)
        DeclareLaunchArgument('remote_control_endpoint', default_value=''),
        DeclareLaunchArgument('rviz', default_value='false'),
    ]

    # The robot model comes from the same modular generator as Gazebo, run once here.
    # xbot2_mujoco converts the URDF to MJCF and merges into it concert_mujoco.xml.xacro
    # (options, sensors) and robot_mjcf.py's output (actuators, joint classes, initial pose).
    def simulator(context):
        requested = ''.join(f' {s}:=' + LaunchConfiguration(s).perform(context) for s in SENSOR_ARGS)
        generator = ['python3', LaunchConfiguration('modular_description').perform(context)]
        out_dir = tempfile.mkdtemp(prefix='concert_mujoco_')
        descriptions = {}
        for kind, xacro_args in (('urdf', 'gazebo_urdf:=false floating_base:=true'),
                                 ('srdf', 'gazebo_urdf:=false')):
            path = os.path.join(out_dir, f'modularbot.{kind}')
            result = subprocess.run(generator + ['-o', kind, '-a'] + (xacro_args + requested).split()
                                    + ['-r', 'modularbot'], capture_output=True, text=True)
            if result.returncode != 0:
                raise RuntimeError(f'{kind} generation failed:\n{result.stderr}')
            with open(path, 'w') as f:
                f.write(result.stdout)
            descriptions[kind] = path

        # the robot's enabled sensors, by MJCF model (mjcf/concert_sensors.xml.xacro, concert_imu.xml.xacro)
        sensors = robot_sensors(context)
        models = {'vectornav': [name for variant, name in sensors['imu'] if variant == 'vectornav'],
                  'vlp16': [name for variant, name in sensors['lidar'] if variant == 'velodyne'],
                  'uss5': [name for variant, name in sensors['ultrasound'] if variant == 'bosch_uss5'],
                  'd435': [name for variant, name in sensors['camera'] if variant == 'realsense']}
        robot_mjcf = os.path.join(get_package_prefix('concert_mujoco'), 'lib', 'concert_mujoco', 'robot_mjcf.py')

        cmd = [
            'python3', '-m', 'xbot2_py_mujoco.simulate',
            '--name', 'concert',
            '--urdf', descriptions['urdf'],
            '--srdf', descriptions['srdf'],
            '--xml-cmd', 'xacro ' + os.path.join(share, 'mjcf', 'concert_mujoco.xml.xacro')
                         + ' spawn_z:=' + LaunchConfiguration('spawn_z').perform(context)
                         + ''.join(f' {model}:={",".join(names)}' for model, names in models.items()),
            '--xml-cmd', f'python3 {robot_mjcf} {descriptions["urdf"]} {descriptions["srdf"]}',
            '--xml', LaunchConfiguration('world').perform(context),
        ]
        if LaunchConfiguration('headless').perform(context) == 'true':
            cmd.append('--headless')
        if LaunchConfiguration('remote_control_endpoint').perform(context):
            cmd += ['--remote-control-endpoint', LaunchConfiguration('remote_control_endpoint').perform(context)]
        actions = [ExecuteProcess(cmd=cmd, additional_env={'PYTHONUNBUFFERED': '1'}, output='screen')]

        # The gz depth sensors also publish a cloud on <depth topic>/points
        for camera in models['d435']:
            actions.append(Node(
                package='depth_image_proc', executable='point_cloud_xyz_node',
                name=camera + '_points',
                remappings=[('image_rect', f'/{camera}/depth/image_raw'),
                            ('camera_info', f'/{camera}/depth/camera_info'),
                            ('points', f'/{camera}/depth/image_raw/points')],
                parameters=[{'use_sim_time': True}],
                output='log',
            ))
        actions += driver_nodes(sensors, True)
        return actions

    # The bridge socket exists once the simulator publishes /clock.
    # --simtime MUST NOT be passed: it waits for Gazebo's time socket.
    xbot2_process = ExecuteProcess(
        condition=IfCondition(LaunchConfiguration('xbot2')),
        cmd=[
            'bash', '-c',
            ['ros2 topic echo --once /clock rosgraph_msgs/msg/Clock > /dev/null && exec xbot2-core -V --hw mj --config ',
             LaunchConfiguration('xbot2_config'), ' --'],
        ],
        output='screen',
    )

    xbot2_gui_server = ExecuteProcess(
        condition=IfCondition(LaunchConfiguration('xbot2_gui')),
        cmd=['xbot2_gui_server', os.path.join(get_package_share_directory('concert_common'), 'config', 'gui', 'gui_server_config.yaml')],
        output='log',
    )

    rviz_node = Node(
        condition=IfCondition(LaunchConfiguration('rviz')),
        package='rviz2',
        executable='rviz2',
        name='rviz',
        output='screen',
        arguments=['-d', os.path.join(get_package_share_directory('concert_common'), 'rviz', 'concert_sensors.rviz')],
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription(args + [OpaqueFunction(function=simulator), xbot2_process, xbot2_gui_server, rviz_node])
