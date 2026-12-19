# symbiote_teleop

Controller window for the Builder Robot. It opens together with the simulation:

```bash
source ~/symbiote_ws/install/setup.bash
ros2 launch symbiote_gazebo br_sim.launch.py
```

To open it on its own: `ros2 run symbiote_teleop controller`.

| | Mouse | Keyboard | Gamepad |
|---|---|---|---|
| Move | Left stick | `W A S D` or arrows | Left stick |
| Turn | Right stick | `Q` / `E` | Right stick |
| Stop | STOP | Space | B |
| Speed: 0.3, 0.8, 1.5 m/s | Slow, Normal, Fast | `1` `2` `3` | Shoulder buttons |
| Robot back to its start zone | Robot to start | `R` | Back |
| Robot and all blocks back | Reset match | | |
| Grab, Place, Flip, Climb | Buttons | `G` `P` `F` `C` | A, X, Y, Start |
| Bring an Earth pair, Sky Block or the Mustika | Buttons | | |

- The robot does Grab, Place, Flip and Climb by itself, on the nearest suitable thing. Moving a
  stick or pressing STOP takes over. See [symbiote_behavior](../symbiote_behavior/README.md).
- The *Bring* buttons stand in for the Transfer Robot (TR), which does not exist yet.
- The keyboard works while the controller window is in front. Switching to another
  window stops the robot.
- **Map / Robot** sets what "up" means: up on the map, whichever way the robot faces
  (default), or the robot's front.
- After a stop, anything still held has to be pressed again.
- Green lines on the map are the range sensors, the yellow line is the robot's path.
- The camera picture is off by default, because it slows the simulation down.
- When nothing is pressed the controller sends nothing, so another program can use
  `/cmd_vel`.

| File | Contents |
|---|---|
| `controller.py` | The window, keys and gamepad buttons |
| `widgets.py` | Sticks and map |
| `link.py` | ROS topics and the simulator's reset services |
| `driving.py` | Speeds, and the step from stick positions to a velocity |

The map's layout is copied from `generate_world.py` in `symbiote_gazebo`. If the arena
changes there, change `widgets.py` too.
