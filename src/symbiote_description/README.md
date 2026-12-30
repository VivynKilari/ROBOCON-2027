# symbiote_description

Model of the Builder Robot (BR) for simulation: a low deck on four lifting legs, with a mast and
a clamp. The design and its reasons are in [builder_robot.md](../../docs/design/builder_robot.md).
Every number is still a concept value. To run it, see
[symbiote_gazebo](../symbiote_gazebo/README.md#builder-robot-simulation).

| File | Purpose |
|---|---|
| `config/br_params.yaml` | **Every size, mass and sensor position. The only file to edit for new numbers.** |
| `urdf/br.urdf.xacro` | The model. Contains no robot dimensions. |

After editing, run `colcon build` and launch again. To try numbers without
building, pass another file: `params:=/full/path/to/my_params.yaml`.

## Frames

`base_link` is the centre of the footprint **on the floor**, with the legs in the driving position: x forward, y left, z up.
So every z in the parameter file is a height above the floor. Units: m, kg, rad, Hz.

Sensor positions are the centre of the sensor's front face, and the sensor looks along
its own x axis. Positive pitch looks down. They do not move with the body: if you change
the body size, change the sensor positions too.

## Parameters

Origin of each default: **Brief** = given in the task; **Datasheet** = typical published
value, entered from memory, so confirm it; **Assumed** = placeholder to be replaced.

| Parameter | Default | Origin | Who confirms |
|---|---|---|---|
| `deck.length`, `width`, `bottom`, `top` | 0.70, 0.64, 0.05, 0.26 | Concept; Rulebook 11.5 limit | Mechanical |
| `deck.mass` | 14 | Assumed: frame, batteries, electronics | Mechanical |
| `legs.front_x`, `rear_x`, `y`, `wheel_radius` | 0.20, -0.28, 0.27, 0.05 | Concept | Mechanical |
| `legs.extend`, `retract` | 0.33, 0.045 | Concept: Level 2 is 0.3 higher | Mechanical |
| `legs.mass`, `speed`, `force` | 2 each, 0.25, 400 each | Assumed | Mechanical |
| `rollers.*` | under the nose and the middle | Concept: carry the robot while climbing | Mechanical |
| `mast.top`, `stage` | 0.68, 0.50 | Concept; Rulebook 11.5 and 11.7 limits | Mechanical |
| `arms.start_z`, `down`, `up`, `reach` | 0.55, 0.255, 0.09, 0.65 | Concept | Mechanical |
| `clamp.open`, `closed`, `drop`, `pad_radius` | 0.39, 0.17, 0.20, 0.045 | Concept: blocks are 0.35 and 0.20 | Mechanical |
| `clamp.grip` | 35 N each finger | Assumed, to be tested on a real clamp | Mechanical |
| masses, speeds and forces of mast, arms, clamp | see the file | Assumed | Mechanical |
| `drive.max_force`, `max_torque` | 150 N, 40 Nm | Assumed: pushes 0.5 times its own weight | Mechanical |
| `drive.max_acceleration`, `max_yaw_acceleration` | 2.0, 6 | Assumed | Mechanical |
| `drive.timeout` | 0.5 | Assumed | Electronics |
| `camera.pose` | x 0.35, y 0, z 0.21, facing forward | Assumed | Electronics |
| `camera.size` | 0.025 x 0.090 x 0.025 | Datasheet, D435i | Electronics |
| `camera.horizontal_fov` | 1.204 (69°) | Datasheet, D435i colour camera | Electronics |
| `camera.image_width`, `image_height` | 848 x 480 | Assumed: a D435i mode | Perception |
| `camera.rate` | 30 | Assumed: a D435i mode | Perception |
| `camera.depth_min`, `depth_max` | 0.3, 10 | Datasheet, approximate | Electronics |
| `imu.pose` | 0, 0, 0.16 | Assumed: inside the deck | Electronics |
| `imu.rate` | 200 | Assumed | Electronics |
| `range_poses.front` | x 0.35, y 0, z 0.09, facing forward | Assumed | Electronics |
| `range_poses.left` | x -0.04, y 0.31, z 0.09, facing left | Assumed | Electronics |
| `range_poses.right` | x -0.04, y -0.31, z 0.09, facing right | Assumed | Electronics |
| `range_sensors.size` | 0.016 x 0.042 x 0.015 | Datasheet, TFmini | Electronics |
| `range_sensors.min`, `max` | 0.3, 12 | Datasheet, TFmini; differs between versions | Electronics |
| `range_sensors.rate` | 100 | Datasheet, TFmini | Electronics |
| `range_sensors.noise_stddev` | 0.01 | Assumed | Electronics |
| `range_sensors.beam_angle` | 0.04 (2.3°) | Datasheet, TFmini | Electronics |
| `odometry.rate` | 50 | Assumed | Navigation |

Height 0.09 for the range sensors is above the 0.05 dividers and below the top of the
0.10 field boundary, so they see the boundary but not the dividers or the L1 barrier.

## Assumptions

The total is 31 kg. The skills in `symbiote_behavior` have the working heights and distances
written into `skills.py`. If legs, arms or clamp change, change them there too.

**Body**
- Simple solid shapes. The inertia of each part is that of a uniform box or cylinder.
- At 0.7 m long the body exactly fills a Start/Retry Zone, with no clearance. The real robot
  needs some: Rulebook 11.5 says it must *strictly* fit.

**Legs, mast and clamp**
- The plugin `smooth_joint` in `symbiote_gazebo` moves each joint at limited speed and
  acceleration. The end stops sit 1 cm beyond the range above.
- The fingers close with a limited force. Once they have closed on an object, the plugin
  `grip_assist` fixes it to the clamp, so a grip never slips in the simulation.

**Drive (a limited push, no wheel modules)**
- The plugin `holonomic_drive` in `symbiote_gazebo` pushes the robot towards the commanded
  velocity. Acceleration, force and torque are limited by the `drive` parameters.
- The wheels are frictionless balls. It pushes only while one of them touches
  something, so it falls off edges normally and cannot drive when it lies on its side.
- There is no wheel slip, steering delay or motor model. Do not tune final controllers
  on it.
- It brakes when no command arrives for `drive.timeout` seconds.
- It climbs the ramp. The stairs are not supported: it can get stuck on them.

**Sensors**
- Colour and depth come from one viewpoint with one field of view. On a real D435i they
  differ slightly. Camera images have no noise or distortion.
- The IMU has no noise or bias. Its orientation is relative to the start heading.
- A range sensor is one exact ray, although the real beam widens with distance. It sees
  collision shapes, not paint.
- With nothing in range, `range` is larger than `max_range` (13 was seen) or infinite.
  Ignore any value above `max_range`.

**Odometry**
- It is the exact simulated pose, without drift. Its origin is the field centre, not the
  start position. A real robot will have neither advantage.
