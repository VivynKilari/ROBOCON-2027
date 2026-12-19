# ROBOCON 2027

ROS 2 workspace for ABU Robocon 2027, "The Pursuit of Mustika Nusantara".

![Simulated arena](docs/images/arena_overview.png)

## Quick start

Developed with ROS 2 Lyrical and Gazebo Sim 10.

```bash
git clone https://github.com/VivynKilari/ROBOCON-2027.git ~/symbiote_ws
cd ~/symbiote_ws
source /opt/ros/lyrical/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build
source install/setup.bash
ros2 launch symbiote_gazebo br_sim.launch.py
```

This opens the arena with the Builder Robot, and a window to drive it with the mouse,
`W A S D` or a gamepad: see [symbiote_teleop](src/symbiote_teleop/README.md). Launch
options and topics are in
[symbiote_gazebo](src/symbiote_gazebo/README.md#builder-robot-simulation).
For the arena alone, launch `arena.launch.py` instead.

If `rosdep` says it is not initialised, run this once, then repeat the step:
`sudo rosdep init && rosdep update`

## Layout

| Path | Contents | Status |
|---|---|---|
| [`src/symbiote_gazebo`](src/symbiote_gazebo/README.md) | Arena world, simulation launch files, table of all dimensions | Working |
| [`src/symbiote_description`](src/symbiote_description/README.md) | Robot models and their parameter file | Placeholder Builder Robot |
| [`src/symbiote_teleop`](src/symbiote_teleop/README.md) | Controller window for driving | Working |
| `src/symbiote_navigation` | Navigation | Not started |
| `src/symbiote_perception` | Perception | Not started |
| `src/symbiote_behavior` | Behaviour | Not started |
| [`docs`](docs/README.md) | Where to get the rulebook, images | |

`build/`, `install/` and `log/` are created by colcon and are not committed.

## Working together

1. Update first: `git switch main && git pull`
2. Make a branch: `git switch -c <package>/<short-topic>`, e.g. `navigation/ramp-approach`
3. Build and test: `colcon build && colcon test && colcon test-result --verbose`
4. Push the branch and open a pull request into `main`.

Name new packages `symbiote_<purpose>`, and files and folders in `snake_case`.

To change the arena, edit `src/symbiote_gazebo/scripts/generate_world.py`, not the
generated `.sdf` file. To change the robot's sizes, mass or sensor positions, edit
`src/symbiote_description/config/br_params.yaml`.
