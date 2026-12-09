"""Sensors of a modular robot, shared by the Gazebo and MuJoCo launch files.

The generator's `-o sensors` lists the robot's sensors by type and variant; the launch arguments
enable them. Topics are those of the robot's drivers, the same in both simulators.
"""

import subprocess

import yaml
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# launch arguments enabling the sensors
SENSOR_ARGS = ('imu', 'velodyne', 'realsense', 'ultrasound', 'drill_camera')


def _names(sensor_names, kind):
    """(variant, name) of sensor_names[kind]: a list, or a dict of variant -> list."""
    node = sensor_names.get(kind) or []
    if isinstance(node, list):
        return [('generic', name) for name in node]
    return [(variant, name) for variant, names in node.items() for name in names]


def is_drill_camera(name):
    return name.startswith('drill_camera')


def robot_sensors(context):
    """Enabled sensors of `modular_description`'s robot: {type: [(variant, name)]}.

    Types: imu, lidar, ultrasound, camera. The drill camera has its own launch argument.
    """
    result = subprocess.run(
        ['python3', LaunchConfiguration('modular_description').perform(context), '-o', 'sensors'],
        capture_output=True, text=True)
    if result.returncode != 0:
        raise RuntimeError(f'sensors generation failed:\n{result.stderr}')
    sensor_names = (yaml.safe_load(result.stdout) or {}).get('sensor_names') or {}
    enabled = {arg: LaunchConfiguration(arg).perform(context).lower() == 'true' for arg in SENSOR_ARGS}
    return {
        'imu': _names(sensor_names, 'imu') if enabled['imu'] else [],
        'lidar': _names(sensor_names, 'lidar') if enabled['velodyne'] else [],
        'ultrasound': _names(sensor_names, 'ultrasound') if enabled['ultrasound'] else [],
        'camera': [(variant, name) for variant, name in _names(sensor_names, 'camera')
                   if enabled['drill_camera' if is_drill_camera(name) else 'realsense']],
    }


def driver_nodes(sensors, use_sim_time):
    """Nodes giving the simulated sensors the topics of the robot's drivers."""
    nodes = []
    ultrasounds = [name for _, name in sensors['ultrasound']]
    if ultrasounds:
        # the robot's ultrasounds publish a Range on /bosch_uss5/<sensor>
        nodes.append(Node(
            package='concert_common',
            executable='uss5_range_relay.py',
            parameters=[{'use_sim_time': use_sim_time, 'sensors': ultrasounds}],
            output='log',
        ))
    for _, camera in sensors['camera']:
        if is_drill_camera(camera):
            # the RealSense driver publishes the drill camera depth registered to the color camera
            nodes.append(Node(
                package='depth_image_proc',
                executable='register_node',
                name=f'{camera}_register',
                remappings=[('depth/image_rect', f'/{camera}/depth/image_raw'),
                            ('depth/camera_info', f'/{camera}/depth/camera_info'),
                            ('rgb/camera_info', f'/{camera}/color/camera_info'),
                            ('depth_registered/image_rect', f'/{camera}/aligned_depth_to_color/image_raw'),
                            ('depth_registered/camera_info', f'/{camera}/aligned_depth_to_color/camera_info')],
                parameters=[{'use_sim_time': use_sim_time}],
                output='log',
            ))
    return nodes
