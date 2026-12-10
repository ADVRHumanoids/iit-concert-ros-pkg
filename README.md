# iit-concert-ros-pkg

This tree is the canonical deployment source for the validated Concert Isaac +
XBot2 flow in this workspace.

The Isaac-side layout now follows the Kyon pattern:

- `concert_isaac`
  - `docker/iit-concert-ros-pkg-isaac`
  - `lib/src`
  - `python/src/concert_isaac`
- `concert_usd`

The top-level mirrors under `concert_robot/concert_isaac` and
`concert_robot/concert_config` are kept temporarily as legacy backups only.

ROS packages for the Concert robot simulation and demonstration.

## Overview

This metapackage contains the following subpackages:

- **concert_common** - Simulator-independent parts of the simulations
- **concert_gazebo** - Gazebo simulation configurations
- **concert_mujoco** - MuJoCo simulation through xbot2_mujoco
- **concert_cartesio** - CartesI/O configuration
- **concert_examples** - Modular robot descriptions and examples
- **concert_odometry_ros2** - Odometry (base estimation) configuration
- **concert_tests** - Test scripts

## Installation

Clone into your ROS 2 workspace and build with colcon:

```bash
cd ~/ros2_ws/src
git clone --recursive https://github.com/ADVRHumanoids/iit-concert-ros-pkg.git
cd ..
colcon build
```

## Usage

### Launch Simulation

```bash
ros2 launch concert_gazebo concert.launch.py
```

### CartesI/O

```bash
ros2 launch concert_cartesio concert.launch.py xbot:=true
```

## Packages

### concert_common

What the Gazebo and MuJoCo simulations share; they differ only in how they talk to their simulator.
- `concert_common.sensors`: the robot's sensors, from the generator's `-o sensors`, enabled by the
  `imu`, `velodyne`, `realsense`, `ultrasound`, `drill_camera` launch arguments, and the nodes giving
  the simulated sensors the topics of the robot's drivers (`uss5_range_relay.py`, the drill camera's
  depth registered to the color camera).
- `config/`: dummy HAL, impedance problem, GUI server configuration. `rviz/concert_sensors.rviz`.

### concert_gazebo

Gazebo simulation world files, model database, and launch files.
`config/` holds the XBot2 configuration used in simulation (`xbot2_basic.yaml`, Gazebo HAL).
The bridges follow the robot's sensors (`concert_common.sensors`).
Its launch arguments are concert_mujoco's (`world`, `spawn_z`, `headless`, sensors, ...), plus the
Gazebo specific `gazebo`, `use_gpu_ray`, `paused`, `verbose`, `use_sim_time`.

### concert_mujoco

MuJoCo simulation. The MJCF is generated at launch from the modular generator
(`concert_example.py`) by xbot2_mujoco, merged with `mjcf/concert_mujoco.xml.xacro`
(actuators, joint defaults, initial pose). `config/` holds the XBot2 configuration
for `--hw mj`.

```bash
ros2 launch concert_mujoco concert_mujoco.launch.py velodyne:=true realsense:=true ultrasound:=true
```

The robot's sensors (`concert_common.sensors`) are simulated by the MJCF models of
`mjcf/concert_sensors.xml.xacro` and `concert_imu.xml.xacro`: VectorNav IMU (`imu`, default on),
Velodyne VLP-16s, RealSense D435s and Bosch USS5 ultrasounds (5 x 5 ray lidars). They publish on
the topics of the Gazebo sensors.
`drill_camera:=true` adds the D435 of the drill module (`drill_camera_E`, also in Gazebo), with its depth
registered to the color camera on `drill_camera_E/aligned_depth_to_color`, as the RealSense driver.
Any `concert_examples` generator works (`modular_description:=`, or `pino.launch.py`):
actuators, joint classes and initial pose are derived from its URDF and SRDF
(`scripts/robot_mjcf.py`). `rviz:=true` opens `concert_common`'s `concert_sensors.rviz`.

### concert_cartesio

CartesI/O inverse kinematics configuration for Cartesian control.

### concert_tests

Test scripts, e.g. `ros2 run concert_tests repeatability.py`.

## Dependencies

- ROS 2 Jazzy
- Gazebo
- XBot2
- CartesI/O

## License

BSD
