<div align="center">

# 🤖 ROBOCON 2027

### A full simulation of ABU Robocon 2027, "The Pursuit of Mustika Nusantara"

Drive our Builder Robot around the arena, before the real robot is built.

![ROS 2 Lyrical](https://img.shields.io/badge/ROS_2-Lyrical-22314E?logo=ros&logoColor=white)
![Gazebo Sim 10](https://img.shields.io/badge/Gazebo_Sim-10-F58113)
![Python](https://img.shields.io/badge/Python-3-3776AB?logo=python&logoColor=white)
![C++](https://img.shields.io/badge/C++-Gazebo_plugin-00599C?logo=cplusplus&logoColor=white)

![The arena from all sides](docs/media/arena_orbit.gif)

**[Quick start](#-quick-start)** · **[Drive it](#-drive-it)** · **[The arena](#%EF%B8%8F-the-arena)** · **[The robot](#-the-robot)** · **[How it works](#%EF%B8%8F-how-it-works)** · **[What's next](#%EF%B8%8F-whats-next)** · **[Join in](#-working-together)**

</div>

---

## 🎬 See it drive

From the start zone, past the raised platform, up the ramp and onto Level 1. The
simulation is on the left, the controller on the right.

![Driving from the start zone up the ramp to Level 1](docs/media/drive.gif)

<sub>Shown at 1.5× speed. [Full-quality video](docs/media/drive.mp4)</sub>

## 🚀 Quick start

You need ROS 2 Lyrical with Gazebo Sim 10.

```bash
git clone https://github.com/VivynKilari/ROBOCON-2027.git ~/symbiote_ws
cd ~/symbiote_ws
source /opt/ros/lyrical/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build
source install/setup.bash
ros2 launch symbiote_gazebo br_sim.launch.py
```

Gazebo and the controller window open. Click the controller, hold `W`, and you're driving.

<details>
<summary><b>Something not working?</b></summary>

| Problem | Try |
|---|---|
| `rosdep` says it is not initialised | `sudo rosdep init && rosdep update`, then repeat the step |
| The simulation runs slowly | Close other apps, and leave the camera picture and RViz off |
| The keyboard does nothing | Click the controller window first |
| "The simulation is paused" | Press *Resume* in the controller |
| The robot is stuck or fell over | Press `R` |

</details>

<details>
<summary><b>Launch options</b></summary>

| Add to the launch command | Effect |
|---|---|
| `start_zone:=1` | Start in the corner zone instead of the inner one |
| `rviz:=true` | Also open RViz |
| `controller:=false` | No controller window |
| `gz_options:="-r -s --headless-rendering"` | No Gazebo window |

For the arena without a robot: `ros2 launch symbiote_gazebo arena.launch.py`.
All options and topics are in [symbiote_gazebo](src/symbiote_gazebo/README.md).

</details>

## 🎮 Drive it

<img src="docs/media/controller.png" alt="The controller window" width="560" align="right">

| | Keyboard | Gamepad |
|---|---|---|
| **Move** | `W A S D` | Left stick |
| **Turn** | `Q` `E` | Right stick |
| **Stop** | `Space` | B |
| **Speed** | `1` `2` `3` | Shoulders |
| **Back to start** | `R` | Back |

Or drag the on-screen sticks with the mouse.

- 🗺️ Live map with the robot's path
- 📏 Distances from the range sensors
- 📷 Optional view through the robot's camera
- 🧭 "Up" means up on the map, whichever way the robot faces

More in [symbiote_teleop](src/symbiote_teleop/README.md).

<br clear="right">

### Made a mess? Reset it.

Everything goes back to its place: the robot and every block.

![Driving through the Sky Blocks, then resetting](docs/media/reset.gif)

## 🏟️ The arena

![The whole arena](docs/media/arena.png)

Built from the dimensions in the official Rulebook and Appendix V1.1. Every size, with
the figure it came from, is in the
[dimension tables](src/symbiote_gazebo/README.md#dimensions).

| | |
|---|---|
| **Game Field** | 11 × 11 m |
| **Level 1** | 6 × 6 m, 0.6 m high, with a ramp and stairs for each team |
| **Level 2** | 3 × 3 m, top at 0.9 m |
| **Central Pillar** | Top at 1.7 m, with a receptacle for the Mustika |
| **Blocks** | 20 Earth Blocks per team and 12 shared Sky Blocks, all movable |

| From above | Sky Blocks | The Mustika |
|:---:|:---:|:---:|
| ![From above](docs/media/arena_top.png) | ![Sky Blocks](docs/media/sky_blocks.png) | ![The Mustika on its pillar](docs/media/mustika.png) |

The Earth Blocks are evenly spaced for now, because the rules let each team choose.

## 🦾 The robot

<img src="docs/media/robot.png" alt="The placeholder Builder Robot" width="420" align="right">

The Builder Robot is a **placeholder box** for now: 0.7 m on each side, the largest size
the rules allow at the start, and 25 kg. Its drive and sensors already work, so navigation
and perception can start before the real design is ready.

| It has | Publishes |
|---|---|
| Colour and depth camera (D435i) | Images, point cloud |
| 3 range sensors (TFmini) | Distance: front, left, right |
| IMU | Orientation, acceleration |
| Drive in any direction | Odometry |

**Mechanical and Electronics:** every size, mass and sensor position is in one file,
[`br_params.yaml`](src/symbiote_description/config/br_params.yaml). Change the number,
rebuild, done.

<br clear="right">

### What the robot sees

![Colour and depth image from the robot's camera](docs/media/robot_view.png)

## 🐛 The flying robot

Our first robot could fly. Not on purpose.

![The old and the new drive hitting the field boundary](docs/media/collision_before_after.gif)

Both sides get the same commands: drive into the boundary, then reverse. The old drive
pushed with unlimited force and ignored gravity, so the robot tipped up and then reversed
into the sky. It ended **1.02 m** above the field.

Now our own Gazebo plugin,
[`holonomic_drive`](src/symbiote_gazebo/src/holonomic_drive.cpp), drives it. Its push is
limited, it works only while the wheels touch something, and it brakes if commands stop.
Automatic tests drive into the boundary, the stairs and the Level 1 wall to keep it that way.

## ⚙️ How it works

```mermaid
flowchart LR
    you(["🧑 Mouse, keyboard<br/>or gamepad"]) --> teleop["symbiote_teleop<br/>controller window"]
    nav["symbiote_navigation<br/>(not started)"] -.-> cmd
    teleop --> cmd(["/cmd_vel"])
    cmd --> bridge["ROS ↔ Gazebo bridge"]
    subgraph gazebo ["Gazebo"]
        drive["holonomic_drive<br/>plugin"] --> robot["Builder Robot"]
        robot <--> arena["Arena and blocks"]
        robot --> sensors["Camera, IMU,<br/>range sensors, odometry"]
    end
    bridge --> drive
    sensors --> bridge2["ROS ↔ Gazebo bridge"]
    bridge2 --> teleop
    bridge2 -.-> perception["symbiote_perception<br/>(not started)"]
```

| Package | What it does | Status |
|---|---|---|
| [`symbiote_gazebo`](src/symbiote_gazebo/README.md) | Arena, drive plugin, launch files | ✅ Working |
| [`symbiote_description`](src/symbiote_description/README.md) | Robot model and its parameter file | 🟡 Placeholder robot |
| [`symbiote_teleop`](src/symbiote_teleop/README.md) | Controller window | ✅ Working |
| `symbiote_navigation` | Driving on its own | ⬜ Not started |
| `symbiote_perception` | Finding blocks and the Mustika | ⬜ Not started |
| `symbiote_behavior` | Match strategy | ⬜ Not started |

## 🗺️ What's next

- [x] Arena to the official dimensions
- [x] Robot that drives, with all its sensors in ROS 2
- [x] Realistic collisions, and a reset that works
- [x] Controller for mouse, keyboard and gamepad
- [ ] Real Builder Robot design
- [ ] Opponent robots that play on their own
- [ ] A better-looking arena
- [ ] Swerve drive instead of the simplified drive
- [ ] Navigation, perception and match strategy

**Known limits:** the robot cannot climb the stairs, the drive has no wheel slip or motor
model, and the odometry is perfect, unlike on a real robot. The gamepad has only been
tested with simulated input.

## 🤝 Working together

1. Update first: `git switch main && git pull`
2. Make a branch: `git switch -c <package>/<short-topic>`, e.g. `navigation/ramp-approach`
3. Build and test: `colcon build && colcon test && colcon test-result --verbose`
4. Push the branch and open a pull request into `main`.

| To change | Edit |
|---|---|
| The robot's sizes, mass or sensor positions | `src/symbiote_description/config/br_params.yaml` |
| The arena | `src/symbiote_gazebo/scripts/generate_world.py`, not the generated `.sdf` |
| The pictures and videos here | Run `python3 docs/tools/make_media.py` to film them again |

Name new packages `symbiote_<purpose>`, and files and folders in `snake_case`. `build/`,
`install/` and `log/` are created by colcon and are not committed.

The official Rulebook and Appendix are not in this repository:
[where to get them](docs/README.md).

<div align="center">
<br>
<sub>Every picture and video here was recorded in this simulation.</sub>
</div>
