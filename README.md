# MRS Dynamics Simulator

A lightweight, non-graphical simulator of heterogeneous vehicles, in the spirit of the [MRS Multirotor Simulator](https://github.com/ctu-mrs/mrs_multirotor_simulator).
The dynamics model is abstracted away, so a single simulation can contain any mix of vehicle types — multirotors, fixed-wings, surface vessels, underwater vehicles, rockets, ... — each with its own ROS interface.

## Packages

| package                           | content                                                                                                     |
|-----------------------------------|-------------------------------------------------------------------------------------------------------------|
| `mrs_dynamics_simulator_core`     | ROS-free, header-only dynamics: the `DynamicsModel` interface, a generic 6-DOF rigid body, the vehicle models |
| `mrs_dynamics_simulator`          | the simulator node, the `Vehicle`, `WorldPlugin` and `RobotPlugin` interfaces, the `VehicleBase` helper, IMU noise |
| `mrs_dynamics_simulator_vehicles` | the vehicle type plugins with their ROS interfaces and model configs, the multirotor HW API plugin          |
| `mrs_dynamics_simulator_plugins`  | example world and robot plugins (position randomization, boids, neighbor counting)                         |
| `mrs_dynamics_simulator_msgs`     | vehicle-specific commands and status messages                                                               |

## Architecture

```
DynamicsSimulator (node)                       steps the time, publishes /clock, collisions, markers
 ├── Environment                               gravity, air/water density, wind, current, ground, water bodies
 ├── WorldPlugin[]       (pluginlib)           can access all vehicles, can modify the environment
 ├── RobotPlugin[][]     (pluginlib)           any number per robot: controls its robot, sees its neighbors
 └── Vehicle[]           (pluginlib)           one plugin per vehicle type, owns its ROS interface
      └── VehicleBase                          spawning, odom/imu/tf, IMU noise, input timeout, thread safety
           └── DynamicsModel (core, no ROS)    step(dt, env), getState(), addExternalWrench(), ...
                └── RigidBodyModel             generic 6-DOF body (Kirchhoff equations, RK4, ground contact)
                     ├── FixedWingModel        Beard & McLain aerodynamic coefficient model
                     ├── MarineVehicleModel    Fossen-style: added mass, damping, buoyancy, thrusters
                     └── RocketModel           gimballed engine, propellant depletion, aerodynamics
```

The simulator treats every vehicle only through the `Vehicle` interface and the common `RigidBodyState` (pose, velocity, angular velocity, acceleration, ground contact).
Everything type-specific — inputs, actuator dynamics, extra sensors, topics — lives in the vehicle plugin.

### Vehicle types

| plugin                                         | models                     | inputs (`~/<name>/...`)                                                        | extra outputs                |
|------------------------------------------------|----------------------------|--------------------------------------------------------------------------------|------------------------------|
| `mrs_dynamics_simulator_vehicles::Multirotor`  | `x500`, `f450`, `t650`, ... | `mrs_msgs` HW API: `actuators_cmd`, ..., `attitude_cmd`, ..., `position_cmd`, `tracker_cmd` | `rangefinder`                |
| `mrs_dynamics_simulator_vehicles::FixedWing`   | `aerosonde`                | `fixed_wing_cmd` (aileron, elevator, rudder, throttle)                          | `air_data`                   |
| `mrs_dynamics_simulator_vehicles::Marine`      | `otter`, `bluerov2_heavy`  | `thruster_cmd` (normalized, per thruster)                                       | `depth`                      |
| `mrs_dynamics_simulator_vehicles::Rocket`      | `hopper`                   | `rocket_cmd` (throttle, gimbal, roll)                                           | `status` (thrust, propellant) |

All vehicles publish `~/<name>/odom`, `~/<name>/imu` (with noise), `~/<name>/imu_default` (noiseless), `~/<name>/on_ground` and, if `publish_tf` is enabled, the `world -> <name>/<body_frame>` TF.
The TF is off by default, as with the MRS UAV System, the body frame is a child of the estimation frames; the demo configs enable it.

The multirotor wraps `UavSystem` from `mrs_multirotor_simulator_core` (the model and the embedded controllers), so its ROS interface is the same as in the MRS Multirotor Simulator.

### Conventions

* world frame: x, y horizontal, z up; gravity along -z,
* body frame: FLU (x forward, y left, z up), the origin is the center of mass,
* rockets: the long axis is the body z axis, the engine pushes along +z.

## Running

```bash
# a single multirotor
ros2 launch mrs_dynamics_simulator dynamics_simulator.launch.py

# a multirotor, a plane, a boat, an ROV and a rocket around a lake
ros2 launch mrs_dynamics_simulator dynamics_simulator.launch.py \
  custom_config:=$(ros2 pkg prefix mrs_dynamics_simulator)/share/mrs_dynamics_simulator/config/mixed_fleet.yaml

# or the tmux session, with rviz and prepared commands
$(ros2 pkg prefix mrs_dynamics_simulator)/share/mrs_dynamics_simulator/tmux/mixed_fleet/start.sh
```

```bash
ros2 topic pub -r 10 /dynamics_simulator/uav1/position_cmd mrs_msgs/msg/HwApiPositionCmd "{position: {x: 5.0, y: 0.0, z: 5.0}}"
ros2 topic pub -r 10 /dynamics_simulator/boat1/thruster_cmd mrs_dynamics_simulator_msgs/msg/ThrusterCmd "{thrusters: [1.0, 0.8]}"
ros2 topic pub -r 10 /dynamics_simulator/rocket1/rocket_cmd mrs_dynamics_simulator_msgs/msg/RocketCmd "{throttle: 0.6}"
```

## Configuration

The configs are layered, **the first file defining a key wins**:

1. the `custom_config` launch argument,
2. `mrs_dynamics_simulator/config/dynamics_simulator.yaml` and `vehicles.yaml`,
3. each vehicle type's defaults: `mrs_dynamics_simulator_vehicles/config/<type>/common.yaml` and `<type>/<model>.yaml`.

A vehicle is spawned by:

```yaml
vehicle_names: ["boat1"]

boat1:
  plugin: "mrs_dynamics_simulator_vehicles::Marine"
  model: "otter"          # the model's params are under "otter/..."
  spawn: {x: 40.0, y: 0.0, z: 0.0, heading: 0.0}  # optional: roll, pitch, forward_velocity
```

A new model of an existing type only needs its parameters, e.g., `my_boat: {...}` with the structure of `otter.yaml`, placed in the custom config.

Water is described as axis-aligned boxes (`environment/water_bodies`); inside them, the ground is at the water body's bottom.
Marine vehicles float or sink according to their buoyancy, aerial vehicles land on the water surface.

Dynamic parameters (`rqt_reconfigure`): realtime factor, pause, collisions, wind, robot plugin neighbor radius.

The settings common to all vehicles are under `vehicle_defaults/...` (`dynamics_simulator.yaml`), each overridable per vehicle as `<name>/...`:
input timeout, `iterate_without_input`, TF, publishers, spawn randomization, IMU noise.
The multirotor's settings (`mrs_dynamics_simulator_vehicles/config/multirotor/common.yaml`) under `ground`, `individual_takeoff_platform`, `rangefinder` and `subscribers` (each input topic can be disabled) are overridable per vehicle in the same way.

The launch argument `name` (default `dynamics_simulator`) sets the node's name, i.e., the topic namespace `/<name>/<vehicle_name>/...`.

### IMU

The IMU noise models are the same as in the MRS Multirotor Simulator (white noise + bias random walk, optionally shaped by FIR filters fit to real IMU data, `config/imu_noise_filters.yaml`).
The defaults are in `dynamics_simulator.yaml` under `vehicle_defaults/imu`, and can be overridden per vehicle under `<name>/imu`.
The noise is toggled and tuned at runtime by the services `~/<name>/{set_imu_noise,set_accel_bias,set_accel_stddev,set_gyro_bias,set_gyro_stddev}`.

Additional IMUs can be rigidly mounted anywhere on any vehicle (`<name>/additional_imus`, see `dynamics_simulator.yaml`); they are published as `~/<name>/imu_<imu>` with their static TF, and include the lever-arm accelerations.

## Plugins

**World plugins** (`mrs_dynamics_simulator::WorldPlugin`) are listed in `world_plugins` and get all the vehicles and the environment.

**Robot plugins** (`mrs_dynamics_simulator::RobotPlugin`) replace the per-UAV plugins of the MRS Multirotor Simulator and work with any robot type:

```yaml
boids:
  address: "mrs_dynamics_simulator_plugins::BoidsRobotPlugin"  # shared by all the robots using it

uav1:
  plugin: "mrs_dynamics_simulator_vehicles::Multirotor"
  model: "x500"
  plugins: ["boids", "neighbor_count"]  # any number, run in this order before each step

robot_plugin:
  uav1:
    boids: {max_speed: 3.0, ...}  # the params of this instance
```

Each instance gets its own robot as `std::shared_ptr<Vehicle>` (state, external wrench, crash, ...) and, every step, read-only snapshots of the robots of any type within `dynamic/robot_plugins/neighbor_radius`.
For the type-specific API, the plugin casts its robot to the vehicle class from the public headers of `mrs_dynamics_simulator_vehicles`, e.g., `std::dynamic_pointer_cast<Multirotor>(robot)->setReference(reference::VelocityHdg{...})`, and refuses to initialize for an unsupported type.
Inputs set this way reset the robot's input timeout just like the ROS commands.

The examples in `mrs_dynamics_simulator_plugins` (ported from the MRS Multirotor Simulator):

* `RandomizePositionWorldPlugin` — randomizes the positions of all the robots (z only for the multirotors) when `world_plugin/<name>/dynamic/trigger` is ticked,
* `BoidsRobotPlugin` — boids flocking of the multirotors (keeps away from all the robots),
* `NeighborCountRobotPlugin` — any robot, logs its neighbors by type,

with their example configs in `mrs_dynamics_simulator_plugins/config/`.

```bash
# the MRS Multirotor Simulator's plugins demo: 50 boids multirotors
$(ros2 pkg prefix mrs_dynamics_simulator_plugins)/share/mrs_dynamics_simulator_plugins/tmux/mrs_plugins_demo/start.sh

# 4 boids multirotors and a boat, randomize their positions via rqt_reconfigure
ros2 launch mrs_dynamics_simulator dynamics_simulator.launch.py \
  custom_config:=$(ros2 pkg prefix mrs_dynamics_simulator_plugins)/share/mrs_dynamics_simulator_plugins/config/plugins_demo.yaml
```

## MRS UAV System HW API (multirotor only)

As with the MRS Multirotor Simulator, the multirotors can be flown by the MRS UAV System through a `mrs_uav_hw_api` plugin (`mrs_dynamics_simulator_hw_api_plugin::Api`), which talks to the simulator only over topics:

```bash
ros2 launch mrs_dynamics_simulator_vehicles multirotor_hw_api.launch.py uav_name:=uav1
```

The tmux sessions of the MRS Multirotor Simulator are ported to `$(ros2 pkg prefix mrs_dynamics_simulator)/share/mrs_dynamics_simulator/tmux/<session>/start.sh`:

| session               | what it runs                                                                                    |
|-----------------------|-------------------------------------------------------------------------------------------------|
| `mrs_one_drone`       | an x500 with the MRS UAV System (core, autostart, takeoff, a goto)                              |
| `mrs_two_drones`      | two x500s with the MRS UAV System, midair-activated, swapping places                            |
| `standalone`          | an a300 without the MRS UAV System, sent to a random point through `position_cmd`               |
| `standalone_400_uavs` | 400 f550s with collisions, only `position_cmd` subscribed, all sent to the same point           |

The sessions' configs use the dynamics simulator's keys (the original configs would also work, see below).

## Compatibility with the MRS Multirotor Simulator

The dynamics simulator is a drop-in replacement of the MRS Multirotor Simulator: replace the package name `mrs_multirotor_simulator` by `mrs_dynamics_simulator`, the rest stays the same.

```bash
export PLATFORM_CONFIG=`ros2 pkg prefix mrs_dynamics_simulator`/share/mrs_dynamics_simulator/config/mrs_uav_system/$UAV_TYPE.yaml
ros2 launch mrs_dynamics_simulator multirotor_simulator.launch.py custom_config:=./config/simulator.yaml
ros2 launch mrs_dynamics_simulator hw_api.launch.py platform_config:=$PLATFORM_CONFIG
```

* `multirotor_simulator.launch.py` runs the simulator as `/multirotor_simulator` (topics `/multirotor_simulator/<uav_name>/...`, `~/uav_poses`),
* `hw_api.launch.py` connects the HW API to it (it wraps `mrs_dynamics_simulator_vehicles/multirotor_hw_api.launch.py` with `simulator_name:=multirotor_simulator`),
* `config/mrs_uav_system/<uav_type>.yaml` are the MRS UAV System platform configs.

The configs of the MRS Multirotor Simulator are accepted as they are.
Their keys, which never appear in the configs of the dynamics simulator, override its defaults, and a deprecation warning names the new key:

| MRS Multirotor Simulator                                    | dynamics simulator                                                     |
|-------------------------------------------------------------|------------------------------------------------------------------------|
| `uav_names`                                                 | `vehicle_names`                                                        |
| `<uav>/type`                                                | `<uav>/model` (+ `<uav>/plugin`, defaults to the multirotor)           |
| `g`, `ground/z`                                             | `environment/g`, `environment/ground_z`                                |
| `ground/enabled`, `individual_takeoff_platform/enabled`     | `multirotor/ground/enabled`, `multirotor/individual_takeoff_platform/enabled` |
| `input_timeout`, `iterate_without_input`                    | `vehicle_defaults/input_timeout`, `vehicle_defaults/iterate_without_input` |
| `publishers/{odometry,imu}/enabled`                         | `vehicle_defaults/publishers/{odometry,imu}`                           |
| `publishers/rangefinder/enabled`                            | `multirotor/rangefinder/enabled`                                       |
| `subscribers/<topic>/enabled`                               | `multirotor/subscribers/<topic>` (`actuators_group_cmd` → `actuators_cmd`) |
| `frames/fcu/{name,publish_tf}`                              | `<uav>/body_frame`, `vehicle_defaults/publish_tf`                      |
| `frames/world/prefix_with_uav_name`                         | `vehicle_defaults/prefix_world_frame`                                  |
| `frames/rangefinder/{name,publish_tf}`                      | `multirotor/rangefinder/{frame,publish_tf}`                            |
| `randomization/...`                                         | `vehicle_defaults/spawn_randomization/...`                             |
| `imu/...`                                                   | `vehicle_defaults/imu/...`                                             |
| `additional_imus/...` (the same for all UAVs)               | `<vehicle_name>/additional_imus/...`                                   |
| `dynamic/uav_plugins/neighbor_radius`                       | `dynamic/robot_plugins/neighbor_radius`                                |

Unchanged: `simulation_rate`, `clock_rate`, `sim_time_from_wall_time`, `frames/world/name`, `dynamic/realtime_factor`, `dynamic/collisions/...`, `<uav>/spawn/...`, `<uav>/plugins`, `world_plugins` and the multirotor model files (`x500: {...}`).

The example plugins of the MRS Multirotor Simulator are ported to `mrs_dynamics_simulator_plugins`, which also registers them under their original names, so the configs referring to them work as they are:

| MRS Multirotor Simulator                                         | dynamics simulator                                                |
|------------------------------------------------------------------|-------------------------------------------------------------------|
| `mrs_multirotor_simulator_plugins::RandomizePositionWorldPlugin` | `mrs_dynamics_simulator_plugins::RandomizePositionWorldPlugin`    |
| `mrs_multirotor_simulator_plugins::BoidsUavPlugin`               | `mrs_dynamics_simulator_plugins::BoidsRobotPlugin`                |
| `mrs_multirotor_simulator_plugins::NeighborCountUavPlugin`       | `mrs_dynamics_simulator_plugins::NeighborCountRobotPlugin`        |
| params under `uav_plugin/<uav_name>/<plugin_name>/...`           | `robot_plugin/<robot_name>/<plugin_name>/...`                     |

A robot plugin loaded under its original name gets its params from `uav_plugin/...`, as before.
Other UAV plugins need to be ported, as the API differs (`mrs_multirotor_simulator::UavPlugin` → `mrs_dynamics_simulator::RobotPlugin`, see the ported examples).

## Adding a vehicle type

1. Implement the dynamics as a `DynamicsModel` in plain C++, typically by deriving `RigidBodyModel` and implementing `computeWrench()` (+ `updateActuators()` for actuator dynamics).
2. Derive a ROS wrapper from `mrs_dynamics_simulator::VehicleBase` and implement:
   * `createModel()` — load the params (`<model>/...`) and build the model,
   * `initializeInterface()` — subscribers for the inputs (call `markInputReceived()`), publishers,
   * optionally `onInputTimeout()`, `publishCustom()`, `beforeStep()`, `defaultConfigFiles()`.
3. Put the class declaration into a public header, so that robot plugins can use its type-specific API.
4. Export it with `PLUGINLIB_EXPORT_CLASS(..., mrs_dynamics_simulator::Vehicle)` and `pluginlib_export_plugin_description_file(mrs_dynamics_simulator plugins.xml)`.

See `mrs_dynamics_simulator_vehicles/src/rocket.cpp` for a compact example.

## Building

Build with optimizations, e.g., `colcon build --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo` (or the MRS colcon mixins).
Without a build type, the code is not optimized and runs ~20x slower (50 multirotors: realtime factor ~0.15 instead of 1).

## Limitations

* The multirotor model (from `mrs_multirotor_simulator_core`) ignores wind and external torques.
* Ground contact is a simple clamp with friction, not a contact model.
* Collisions are sphere-sphere, with one radius per vehicle.
* The marine model uses diagonal added mass and damping and a prismatic hull approximation for buoyancy (no waves).
* The `bluerov2_heavy` parameter set is pitch-unstable in open-loop forward flight above ~0.5 m/s (see its config).
* There is no HW API plugin for the other vehicle types, as the MRS UAV System only supports multirotors.
