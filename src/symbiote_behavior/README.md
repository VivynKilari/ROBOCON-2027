# symbiote_behavior

What the Builder Robot can do by itself. The simulation starts it automatically, and the
buttons of the [controller](../symbiote_teleop/README.md) use it.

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

## Limits

- Red team only.
- Object positions come straight from the simulator, until `symbiote_perception` can find them.
- On Level 2 the robot can only flip a Sky Block that stands diagonally to the field. At a corner
  there is no room to stand any other way.
- `cancel` in the middle of a climb leaves the legs out. Then use *Robot to start*.
- There is no match strategy yet: a person chooses the next skill.
