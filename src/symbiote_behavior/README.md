# symbiote_behavior

What the Builder Robot (BR) does by itself. There are three separate parts:

- **[Match logic](#match-logic):** builds a tower without anybody's help.
- **[Skills](#skills):** single actions, started with the buttons of the
  [controller](../symbiote_teleop/README.md).
- **[Match planner](#match-planner):** estimates the score of different strategies, on paper only.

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
colcon test --packages-select symbiote_behavior        # rules, state machine, planner; seconds
colcon test --packages-select symbiote_gazebo          # in the simulator, about 12 minutes
colcon test-result --verbose
```

`test_match.py` in `symbiote_gazebo` plays a whole tower with a Freeze, a gripper failure and a
Retry. It is skipped if `nav2_msgs` is not installed.

## Match planner

Estimates what different strategies score in a 180 second match. It plays 1000 random matches per
strategy, action by action, against the clock. It needs no simulator and takes about a second.

```bash
ros2 run symbiote_behavior match_planner                  # the tables below
ros2 run symbiote_behavior match_planner --speed 1.5      # if the BR were 1.5 times as fast
ros2 run symbiote_behavior match_planner --file my_numbers.yaml --matches 5000 --seed 1
```

> **The numbers are placeholders.** All times of the BR were measured in our own simulation; all
> failure chances, all times of the TR and all times of the opponent are guesses. Use the results to
> compare strategies and to see what matters, not to predict a real score. Each number is marked
> `SIM` or `GUESS` in [`config/match_planner.yaml`](config/match_planner.yaml), the only file to edit
> when real data arrives.

### Results

"Mustika" is the share of matches in which it is enshrined. With another `--seed` the averages
change by up to about 7 points, so smaller differences mean nothing.

**The opponent leaves our Sky Blocks alone**

| Strategy                                               | Average | Best | Worst | Mustika |
|--------------------------------------------------------|--------:|-----:|------:|--------:|
| A  L1 towers only                                      |     238 |  270 |    90 |      0% |
| B  Two L1 towers, then Mustika                         |     285 |  420 |    75 |     47% |
| C  Shared L1 tower first, then own tower, Mustika      |     274 |  420 |    60 |     43% |
| D1  As B, spare time: more L1 towers                   |     285 |  420 |    75 |     47% |
| D2  As B, spare time: flip Sky Blocks, then towers     |     285 |  420 |    75 |     47% |
| E  Shared L2 tower first, then own L1 tower, Mustika   |     234 |  490 |    90 |      1% |

**The opponent flips our shared Sky Block 20 s after it is placed**

| Strategy                                               | Average | Best | Worst | Mustika |
|--------------------------------------------------------|--------:|-----:|------:|--------:|
| A  L1 towers only                                      |     238 |  270 |    90 |      0% |
| B  Two L1 towers, then Mustika                         |     253 |  380 |    75 |     47% |
| C  Shared L1 tower first, then own tower, Mustika      |     159 |  420 |    60 |      1% |
| D1  As B, spare time: more L1 towers                   |     253 |  380 |    75 |     47% |
| D2  As B, spare time: flip Sky Blocks, then towers     |     253 |  380 |    75 |     47% |
| E  Shared L2 tower first, then own L1 tower, Mustika   |     177 |  200 |    90 |      0% |

**The opponent flips it at 178 s, too late to answer**

| Strategy                                               | Average | Best | Worst | Mustika |
|--------------------------------------------------------|--------:|-----:|------:|--------:|
| A  L1 towers only                                      |     221 |  230 |    90 |      0% |
| B  Two L1 towers, then Mustika                         |     250 |  380 |    75 |     47% |
| C  Shared L1 tower first, then own tower, Mustika      |     234 |  380 |    60 |     43% |
| D1  As B, spare time: more L1 towers                   |     250 |  380 |    75 |     47% |
| D2  As B, spare time: flip Sky Blocks, then towers     |     250 |  380 |    75 |     47% |
| E  Shared L2 tower first, then own L1 tower, Mustika   |     154 |  410 |    90 |      1% |

### What this says

1. **B is the best plan with these numbers**, but there is almost no time to spare: if nothing goes
   wrong, the Mustika is enshrined at 169 s. One Retry, or two failed pick-ups, can be enough to
   miss it.
2. **D is the same as B for now.** There is no spare time: only the way down from Level 2 takes
   14 s. It starts to pay when the BR gets faster. At 1.5 times the speed, B averages 370, D1 378
   and D2 399.
3. **Build the shared tower second, not first (B, not C).** The mandate needs both towers standing at
   the same time. In C the shared tower waits about 43 s for the second one, and a flip in that
   time blocks the Mustika: 1 % instead of 43 %. In B the mandate is reached the moment the shared
   tower stands, and it is permanent (3.6.2).
4. **A flip costs B 40 points, not the Mustika.** The opponent also gains these 40. Only D2 would
   flip it back, and it has no time to.
5. **The TR's trip for the Mustika decides between A and B.** Average score by the seconds from the
   mandate until the TR holds the Mustika out:

   | | 10 s | 20 s (used) | 30 s | 40 s |
   |---|---:|---:|---:|---:|
   | A | 238 | 238 | 238 | 238 |
   | B | 310 | 285 | 224 | 169 |

6. **A slower BR loses the Mustika completely.** At 0.8 times the simulated speed, B enshrines it in
   0 % of the matches and averages 162; A averages 192 and E 218.
7. **Carrying two stacked Earth Blocks is essential.** If the organisers do not allow it (3.5.2),
   set `carry_pairs: false`: B then averages 151 and never reaches the Mustika, A averages 168 and
   E 203.

### Strategies

| | In this order |
|---|---|
| A | Own corner south, own corner north, shared south, shared north; no Mustika |
| B | Own corner south, shared south, Mustika; then it stops |
| C | Shared south, own corner south, Mustika; then it stops |
| D1 | As B, then more Level 1 towers |
| D2 | As B, then flip every Sky Block that shows the opponent's colour, then more Level 1 towers |
| E | Shared tower on Level 2, own corner south, Mustika. Added because "shared tower first" can also mean Level 2 |

### Planner assumptions

**Scoring and rules**

1. Points as in Rulebook V1.1, chapter 8: 5 per delivered block; Earth Blocks 10 and 20 on Level 1,
   20 and 40 on Level 2; Sky Block 40 or 80; Mustika 250. The score is ours alone; what the opponent
   scores is not counted.
2. Tower order, carry limits and the mandate are checked by the same `rules.py` as in the real match
   logic.
3. C also needs a second tower before the Mustika, because the mandate asks for two.
4. The TR may fetch the Mustika only after the mandate (4.5.1), so the BR always waits for it.
5. Something counts only if its action ends before 180 s. That is slightly strict: the end of a
   `place` is pulling the arms in, after letting go.
6. Whoever flips a Sky Block gets its points only. The Earth Blocks stay with the team that placed
   them (8.3.3).

**Times of the BR**

7. Measured with `measure_times.py` of [symbiote_gazebo](../symbiote_gazebo/README.md), which runs the
   [skills](#skills). As a check, the actions of B up to the Mustika were run once in one go in the
   simulator: 149.5 s, the planner adds up 149.3 s.
8. The simulated robot is better than a real one: exact positions, no slip, at most 0.8 m/s, and a
   simplified drive. There are one to five measurements per action, most within
   0.5 s of each other; climbing down took 12.2 and 15.3 s.
9. The times are those of the skills, not of the [match logic](#match-logic), which fetches one block at
   a time and backs off to check each one. No time is included for looking for blocks or checking
   them with the camera.
10. Every time varies evenly by up to 15 % both ways. This is a guess.
11. Driving takes the same time in both directions, loaded or not. Waiting for the opponent's robot in
    a Shared Area is not included.
12. The robot does not get faster by overlapping actions, for example raising the arms while it drives.

**Failures** (all chances are guesses, and independent of each other)

13. Picking up fails: the block stays there, try again.
14. Placing Earth Blocks fails: they are invalid (5.1.4), new ones are fetched. A stacked pair is lost
    as a whole.
15. Placing a Sky Block fails: it is invalid and a Forced Retry follows (6.3).
16. Driving or climbing fails: a Retry. It takes 10 s, then the BR goes on from the L1 Retry Zone, or
    from the start if it has not been on Level 1 yet (5.3.1). It keeps blocks but loses the Mustika.
17. Receiving or enshrining the Mustika fails: it is taken away and the TR fetches another (6.2).
18. Flipping fails: the tower is restored and a Forced Retry follows (3.5.8).
19. Towers never fall over later, and the BR never breaks down for good.

**The TR** (all guesses, as the simulation has none)

20. It brings two stacked Earth Blocks and a Sky Block at a time: the first load after 30 s, each
    further one takes 30 s. It loses 5 % of the loads and then fetches another.
21. It puts down the next load only when the Transfer Area is empty or the BR needs a block that is not
    there. It could earn 5 points per block by delivering more; that is left out for all strategies.
22. In the Mustika strategies it brings only the loads needed for two towers, then waits at the
    Mustika Pillar. It holds the Mustika out 20 s after the mandate and fetches blocks again once it
    is enshrined.
23. There are always enough blocks, and both robots never block each other on the ramp.

**The opponent** (all guesses)

24. It completes its own tower on the shared north spot at 100 s, unless we are building there already.
25. It flips a Sky Block of ours once, on a shared tower, and always succeeds. It never flips one back
    after us, and never enshrines the Mustika before us.
26. If the flip comes before the mandate, the BR finishes its second tower and then flips a block back.
27. Every Sky Block can be flipped. In the simulation this is only true for blocks that stand
    diagonally: beside a square one on a shared spot the BR has no room.

**The plan**

28. The BR follows its plan to the end. It does not give up the Mustika for more towers when the time
    gets short, and B and C do nothing with time that is left.
29. Red team only, as everything in this package.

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
