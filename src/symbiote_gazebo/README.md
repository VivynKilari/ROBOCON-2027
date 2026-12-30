# symbiote_gazebo

ABU Robocon 2027 arena ("The Pursuit of Mustika Nusantara") for Gazebo (gz sim).

```bash
cd ~/symbiote_ws
colcon build --packages-select symbiote_gazebo
source install/setup.bash
ros2 launch symbiote_gazebo arena.launch.py
```

Without the GUI: add `gz_options:="-r -s"`.

To include the robot, see [Builder Robot simulation](#builder-robot-simulation).

| File | Purpose |
|---|---|
| `scripts/generate_world.py` | All dimensions and colours. Edit this one. |
| `scripts/measure_times.py` | Measures how long each action of the BR takes, for the [match planner](../symbiote_behavior/README.md#match-planner). About 4 minutes. |
| `worlds/robocon2027.sdf` | Generated world. Do not edit by hand. |
| `launch/arena.launch.py` | Opens the world without a robot. |
| `launch/br_sim.launch.py` | Arena, Builder Robot, ROS bridge, controller and RViz. |
| `launch/match_sim.launch.py` | The same, plus the [match logic](../symbiote_behavior/README.md#match-logic). |
| `src/holonomic_drive.cpp` | Gazebo plugin that drives the robot. |
| `src/smooth_joint.cpp` | Gazebo plugin that moves the legs, mast and clamp. |
| `src/grip_assist.cpp` | Gazebo plugin that holds gripped objects to the clamp. |
| `symbiote_gazebo/headless.py` | Runs the arena and robot step by step, for tests and films. |
| `test/test_match.py` | Plays a match with Freeze, Retry and a failing gripper. |
| `test/test_skills.py` | Runs every skill and checks where the objects end up. |
| `symbiote_gazebo/robot_world.py` | Puts the robot into the world file, so a reset keeps it. |
| `test/test_drive.py` | Drives into obstacles and up the ramp, and checks the result. |
| `config/br_bridge.yaml` | Topics bridged between ROS 2 and Gazebo. |
| `rviz/br_sim.rviz` | RViz layout. |

After editing the script, run `python3 scripts/generate_world.py` and rebuild.

**Frame:** metres; origin at the field centre on the ground; +x to the Blue side (right),
+y to the Storage Area side (top of Figure 3.1), +z up. Red is at x < 0.

Sources: Appendix V1.1 ("Fig") and Rulebook V1.1 ("RB"). Positions marked
*derived* are sums of dimensions printed in the figures cited.

## Builder Robot simulation

```bash
source ~/symbiote_ws/install/setup.bash
ros2 launch symbiote_gazebo br_sim.launch.py
```

This opens Gazebo and the [controller window](../symbiote_teleop/README.md), which
drives the robot by mouse, keyboard or gamepad and has the reset buttons. Gazebo's own
reset button works too; if the simulation is paused afterwards, press *Resume* in the
controller.

To drive from a terminal instead, add `controller:=false` and run
`ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p repeat_rate:=10.0`.
The repeat rate is needed because the robot stops after 0.5 s without a command.

| Launch argument | Default | Meaning |
|---|---|---|
| `start_zone` | `2` | Red Start/Retry Zone: `1` = corner, `2` = inner |
| `yaw` | pi/2 | Start heading in radians; pi/2 faces the field |
| `params` | `br_params.yaml` | Robot parameter file |
| `controller` | `true` | Open the controller window and read a gamepad |
| `rviz` | `false` | Open RViz (slows the simulation down) |
| `gz_options` | `-r` | gz sim flags; `"-r -s --headless-rendering"` runs without a window |

Robot parameters and assumptions: [symbiote_description](../symbiote_description/README.md).

### Start position

| Zone | Centre x, y (m) | Source |
|---|---|---|
| 1, corner | -5.15, -5.15 | Fig 3.2a, mirrored to the Red side |
| 2, inner | -4.35, -5.15 | Fig 3.2a, mirrored to the Red side |

Assumed: the Rulebook lets the team choose the BR's zone, and states no heading. Zone 2
is the default because a 0.7 m body touches the boundary on one side there, not two.

### Topics

| ROS 2 topic | Type | Frame |
|---|---|---|
| `/cmd_vel` (input) | `geometry_msgs/Twist` | `base_link` |
| `/odom` | `nav_msgs/Odometry` | `odom` to `base_link` |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | |
| `/imu/data` | `sensor_msgs/Imu` | `imu_link` |
| `/camera/color/image_raw` | `sensor_msgs/Image` | `camera_optical_frame` |
| `/camera/color/camera_info` | `sensor_msgs/CameraInfo` | `camera_optical_frame` |
| `/camera/depth/image_raw` | `sensor_msgs/Image`, 32FC1, metres | `camera_optical_frame` |
| `/camera/depth/points` | `sensor_msgs/PointCloud2` | `camera_link` |
| `/range/front`, `/range/left`, `/range/right` | `sensor_msgs/Range` | `range_*_link` |
| `/joint_states` | `sensor_msgs/JointState` | |
| `/joint_command/<joint>` (input) | `std_msgs/Float64`, metres or radians | |
| `/grip` (input) | `std_msgs/String`: objects to hold, empty = let go | |
| `/clock` | `rosgraph_msgs/Clock` | |

The topics of the robot's skills are in [symbiote_behavior](../symbiote_behavior/README.md).

Your own nodes need `use_sim_time:=true`. Topic names carry no robot prefix; add one
before a second robot joins the same simulation.

### If it runs slowly

Simulated sensor rates drop together with the simulation speed (bottom right in Gazebo).
Leave RViz and the controller's camera picture off, or run without the Gazebo window.

## Dimensions

### Field and ground

| Item | Value (m) | Position (m) | Source |
|---|---|---|---|
| Game Field, inside the boundary | 11 x 11 | x, y = ±5.5 | Fig 3.1, 3.2 caption |
| Start/Retry Zones, 2 per team | 0.7 x 0.7, gap 0.1 | \|x\| 4.8 to 5.5 and 4.0 to 4.7; y -5.5 to -4.8 | Fig 3.2a |
| Storage Area | 2.0 (x) x 1.0 (y) | \|x\| 3.5 to 5.5; y 4.5 to 5.5 | Fig 3.2b |
| Ground Shared Area, Sky Blocks | 1.2 x 1.2, 0.65 from boundary | centre (0, -4.25) | Fig 3.2c, 3.6 |
| Sky Block grid | 5 x 5 cells of 0.2, margin 0.1 | centre (0, -4.25) | Fig 3.2c |
| Ground Shared Area, Mustika Pillar | 1.0 x 1.0, 0.75 from boundary | centre (0, 4.25) | Fig 3.2d, 3.6 |

### Level 1 and access

| Item | Value (m) | Position (m) | Source |
|---|---|---|---|
| Level 1 | 6 x 6, height 0.6 | x, y = ±3; 2.5 from the boundary | Fig 3.1, 3.3, 3.6 |
| Ramp | 3.5 long, 1.0 wide, rise 0.6 | \|x\| 3 to 4; foot y 2.7, top y -0.8 | Fig 3.3, 3.7 |
| Transfer Area | 1.0 x 1.0, height 0.6 | \|x\| 3 to 4; y -1.8 to -0.8 | Fig 3.3, 3.7, 3.8 |
| Stairs | 3 steps, each 0.3 long, 1.0 wide, 0.15 high | \|x\| 3 to 4; y -2.7 to -1.8 | Fig 3.3, 3.7, 3.8 |
| Margin from L1 edge to ramp foot / first step | 0.3 | | Fig 3.3, 3.7 |
| L1 Retry Zone | 0.7 x 0.7 | \|x\| 1.5 to 2.2; y 2.27 to 2.97 | Fig 3.3 |
| L1 Building Spots, corners (4) | 0.5 x 0.5 | \|x\|, \|y\| 2.47 to 2.97 (*derived*) | Fig 3.3 |
| L1 Shared Areas (2) | 1.0 (x) x 0.75 (y) | \|x\| < 0.5; \|y\| 2.22 to 2.97 | Fig 3.3, Detail A |
| L1 Building Spots, centre line (2) | 0.5 x 0.5 | \|x\| < 0.25; \|y\| 2.47 to 2.97 | Fig 3.3, Detail A |

### Level 2 and pillars

| Item | Value (m) | Position (m) | Source |
|---|---|---|---|
| Level 2 | 3 x 3, 0.3 above Level 1, top at 0.9 | x, y = ±1.5 | Fig 3.3 to 3.6 |
| L2 Building Spots, corners (4) | 0.5 x 0.5 | \|x\|, \|y\| 1.0 to 1.5 | Fig 3.4 |
| Central Pillar | Ø0.27, height 0.8, top at 1.7 | (0, 0) | Fig 3.4, 3.5 |
| Mustika Pillar | Ø0.27, height 0.5 | (0, 4.25) | Fig 3.2d, 3.5, 3.6 |
| Receptacles | Ø0.18, depth 0.1 | top of each pillar | Fig 3.5 |

### Fences

| Item | Section, width x height (m) | Position (m) | Source |
|---|---|---|---|
| Game Field Boundary | 0.05 x 0.10 | inner face at ±5.5 | Fig 3.2 caption, 3.10a |
| Center Divider, ground | 0.03 x 0.05 | x = 0; y 4.75 to 5.5, 3.0 to 3.75, -3.65 to -3.0, -5.5 to -4.85 | Fig 3.9, 3.10b |
| Center Divider, Level 1 | 0.03 x 0.05 | x = 0; \|y\| 1.5 to 2.22 | Fig 3.9, 3.10d |
| L1 Perimeter Barrier | 0.03 x 0.05 | inside the L1 edge; open at y -1.8 to -0.8 | Fig 3.3, 3.9, 3.10c |

### Game objects

| Item | Value | Source |
|---|---|---|
| Earth Block, 20 per team | 0.35 m cube, 0.6 kg | Appendix section 2, Fig 2.1 |
| Sky Block, 12 | 0.2 m cube, 0.22 kg, red half and blue half | Appendix section 2, Fig 2.1 |
| Sky Block cells | light-yellow cells, centre empty | Fig 3.2c |
| Sky Block colour direction | per block | RB Figure 4 |
| Mustika | Ø0.21 m; 0.27 kg (middle of 260 to 280 g) | Fig 2.1, 3.5; RB section 2 |
| Mustika start position | seated on the Mustika Pillar | Fig 3.5; RB 4.1.5 |

A Sky Block's red half is its local +z side.

## Not stated in the documents

1. **Earth Block positions.** Each team places its own blocks inside the Storage Area,
   at most two high (RB 4.1.3). The world uses 5 x 2 columns, two high: the only
   axis-aligned grid that fits. The equal gaps (0.0417 m in x, 0.1 m in y) are a
   **placeholder**; change `earth_blocks()` to your own layout.
2. **Colours of the 5 x 5 grid cells.** Section 14 has none, so the grid is not painted.
3. **Block colours.** Section 14 refers to the Appendix, which has photos only. The RGB
   values are sampled from those photos and depend on their lighting.
4. **Mustika colour.** Given as Pantone; the ball is plain yellow (approximate sRGB of
   1235C), without the blue panels.
5. **Colour of the Transfer Area sides.** Ramp colour is used, as drawn in Fig 3.7.
6. **Friction, restitution and block inertia.** Friction and restitution are gz defaults.
   Inertia assumes thin-walled hollow objects.

## Where the figures and section 14 disagree

Section 14 is used; the Appendix calls its own figure colours "indicative only".

| Item | Figures | Section 14 (used) |
|---|---|---|
| Storage Area | strong red / blue | same as the Ground Area, so it has no visible outline |
| L1 Perimeter Barrier | brown | grey 190-190-185 |
| Shared Areas | grey | cream 245-240-200 |

## Modelling choices

- Boxes and cylinders only, except the Mustika, which is a sphere primitive.
- Receptacle: ring of 24 boxes on a solid cylinder, so the ball really sits in it.
- Ramp: one tilted 0.05 m slab, with boxes filling the space below it.
- Painted areas are visual only, 2 mm per layer (up to 6 mm). Collision surfaces are at
  the exact heights above, so objects look sunk by that amount.
- Colours are converted from sRGB to linear in the SDF, because gz renders them as
  linear. The SDF numbers are therefore not RGB/255; the lit result matches section 14.
- The ground is 0.1 m thick and ends at the field; there is no floor outside it.
