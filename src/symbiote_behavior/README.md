# symbiote_behavior

What the Builder Robot (BR) does by itself. There are two separate parts:

- **[Match logic](#match-logic):** builds a tower without anybody's help.
- **[Skills](#skills):** single actions, started with the buttons of the
  [controller](../symbiote_teleop/README.md).

The match logic does not use the skills yet: its gripper is a fake one. Do not press skill
buttons or drive by hand while a match runs; both would steer the same robot.

## Match logic

A plain Python state machine. The first version builds one full tower: earth, earth, sky.

```bash
sudo apt install ros-lyrical-nav2-msgs       # once; rosdep install does it too
cd ~/symbiote_ws && colcon build && source install/setup.bash
ros2 launch symbiote_gazebo match_sim.launch.py
```

Then, in other terminals (also with `source install/setup.bash`):

```bash
ros2 service call /match/start  std_srvs/srv/Trigger
ros2 service call /match/freeze std_srvs/srv/Trigger
ros2 service call /match/resume std_srvs/srv/Trigger
ros2 service call /match/retry  symbiote_interfaces/srv/Retry "{zone: start}"    # or l1
ros2 topic echo /match/state
ros2 param set /fake_gripper fail 1          # the next pick or place fails; -1 = all
```

After a Retry the BR waits for `start` again, as the referee has to allow the restart.

| Launch argument | Default | Meaning |
|---|---|---|
| `auto_start` | `false` | Start as soon as everything is ready |
| `spot` | `l1_shared_south` | Building Spot; the other choice is `l1_shared_north` |
| `gripper_fail`, `gripper_delay` | `0`, `2.0` | Failures on purpose; seconds per action |
| `tr_order` | `earth,earth,sky` | What the TR stand-in delivers; try `sky,earth` |
| `log_folder` | `~/symbiote_match_logs` | One CSV file per run, one line per state change |
| `sim_navigation`, `sim_detector` | `true` | `false` = do not start the stand-in, use the real node |

The arguments of `br_sim.launch.py` work too, for example `controller:=false`.

![State diagram](docs/match_states.png)

The diagram is drawn from the table that the robot runs. After changing `TRANSITIONS`, draw it
again; a test fails if it is out of date:

```bash
ros2 run symbiote_behavior state_diagram src/symbiote_behavior/docs
```

This writes Mermaid (`.mmd`), Graphviz (`.dot`), SVG and PNG. For the Stage I document, use the
SVG or PNG.

### Rules enforced

| Rule | Rulebook | Tests in `test/` |
|---|---|---|
| At most 2 blocks | 3.4.4 | `test_carries_two_blocks` |
| No block together with the Mustika | 3.6.7 | `test_mustika_is_carried_alone` |
| Earth, earth, sky; anything else is rejected | 3.5.2 | `test_out_of_order_is_rejected` |
| Mustika only after 2 Complete Towers, 1 in a Shared Area | 3.6.1, 3.6.7 | `test_mustika_needs_two_towers_one_shared` |
| Freeze pauses everything, Resume continues | 11.4 | `test_freeze_and_resume` and others |
| Retry: Start/Retry Zone or L1 Retry Zone | 5.3.1 | `test_retry_goes_to_the_zone` and others |

This version never fetches a Mustika, so the Mustika rules are enforced in `rules.py` and tested,
but the match does not reach them yet.

### What is real and what is not

| Part | Interface | Now |
|---|---|---|
| Match logic, rules, alignment, verification | | Real |
| Navigation | `navigate_to_pose` (`nav2_msgs`) | **Stand-in** `sim_navigation`: there is no Nav2 set-up in this repository yet |
| Detector | `detections` (`vision_msgs/Detection3DArray`) | **Stand-in** `sim_detector`: true positions, limited to what the camera can see, with 4 mm noise |
| Gripper | `handle_block` (`symbiote_interfaces`) | Fake, as planned: waits, then moves the block by magic |
| TR, and carrying the BR at a Retry | | Stand-in `sim_crew` |

The real detector must publish the classes `earth`, `sky` and `spot` (a Building Spot), with the
centre of each object, the picture's own time stamp, and a Sky Block's red side as its +z axis.

### Assumptions

1. **Once the Mustika is allowed, it stays allowed**, even if the opponent flips a tower. Rule
   3.6.2 says so.
2. **The L1 Retry Zone needs the BR to have been completely on Level 1 before** (5.3.1).
3. **At a Retry, people carry the BR** to the zone. It does not drive there. A held block is kept,
   a Mustika is taken away (5.3.2).
4. **Freeze cancels the running action and Resume starts it again**, because Nav2 cannot pause.
   An action that finished at the moment of the Freeze is not repeated.
5. **The BR carries one block at a time**, although two are allowed.
6. **It tries three times**, then stops and waits for a Retry.
7. **A block that the camera does not find after placing counts as lost.** People remove it, and
   the same kind is fetched again.
8. **The BR backs off to 2 m to verify.** From close up, the low camera cannot see the top of the
   tower. Only the two Building Spots on the centre line leave that much room, so only they can be
   chosen. The others need a higher or tilted camera.
9. **Positions are those of the simulator** (`odom`, without drift). With Nav2, set `field_frame`
   to `map`.
10. **Red team only.**

| File | Contents |
|---|---|
| `symbiote_behavior/match/rules.py` | The rules, without ROS |
| `symbiote_behavior/match/machine.py` | States and transitions, without ROS |
| `symbiote_behavior/match/node.py` | ROS: navigation, camera, gripper, services |
| `symbiote_behavior/match/log.py`, `diagram.py` | State log, state diagram |
| `symbiote_behavior/stand_ins/` | Everything that will be replaced |

### Tests

```bash
colcon test --packages-select symbiote_behavior        # rules and state machine, seconds
colcon test --packages-select symbiote_gazebo          # in the simulator, about 12 minutes
colcon test-result --verbose
```

`test_match.py` in `symbiote_gazebo` plays a whole tower with a Freeze, a gripper failure and a
Retry. It is skipped if `nav2_msgs` is not installed.

## Skills

The simulation starts them automatically.

| Skill | What happens |
|---|---|
| `grab` | Takes what lies in the Transfer Area. A stacked pair of Earth Blocks is lifted as one. |
| `place` | Puts it where it belongs: Earth Blocks on a free Building Spot or a single block, a Sky Block on a tower of two with red up, the Mustika on the Central Pillar. |
| `flip` | Turns the Sky Block on a tower close by, so that red is up. |
| `climb` | Goes up to Level 2, or back down to Level 1. |
| `deliver pair`, `deliver sky`, `deliver mustika` | **Stand-in for the TR:** puts the object in the Transfer Area, or the Mustika into the clamp. |
| `cancel` | Stops where it is. |
| `reset` | Lets go and folds up. |

Try it: drive up the ramp to the Transfer Area, then press *Earth pair*, *Grab*, *Place*.

Each skill chooses the nearest suitable target and refuses with a reason if there is none, for
example because the robot is on the wrong level. It finds its own way over short distances; drive
closer if it does not.

| Topic | Type | |
|---|---|---|
| `/skill` (input) | `std_msgs/String` | A name from the table |
| `/skill_status` | `std_msgs/String` | `busy`, `done`, `failed`, `cancelled` or `idle`, then a text |

| File | Contents |
|---|---|
| `symbiote_behavior/field.py` | What the robot knows of the field, and where it can stand and drive |
| `symbiote_behavior/skills.py` | The skills, without ROS |
| `symbiote_behavior/skills_node.py` | The ROS node |

### Limits

- Red team only.
- Object positions come straight from the simulator, until `symbiote_perception` can find them.
- On Level 2 the robot can only flip a Sky Block that stands diagonally to the field. At a corner
  there is no room to stand any other way.
- `cancel` in the middle of a climb leaves the legs out. Then use *Robot to start*.
- A person chooses the next skill.
