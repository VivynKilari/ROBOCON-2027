# Builder Robot design

Agreed on 2026-12-19. Concept for Mechanical to build from, and the model for the simulation.
Rule numbers refer to Rulebook V1.1.

## What it must do

| Rule | Consequence |
|---|---|
| 11.3 The BR is fully automatic | The controller window is only for testing. Every action is a skill that a match program can call. |
| 11.5, 11.7 At most 0.7 m cube at the start, then 1.4 x 1.0 x 1.2 m | Mast in two stages; arms slide out in two stages. |
| 11.8 BR and TR together at most 60 kg | Target 32 kg, leaving 28 kg for the TR (assumed split). |
| Level 2 is 0.3 m above Level 1, without stairs | Lifting legs. |
| 3.4.4 At most two blocks, 3.4.6 no block together with the Mustika | One clamp. It lifts a stacked pair by its lower block. |
| 3.5.4 Only Sky Blocks on Level 2 require standing there | Earth Blocks are placed on Level 2 from Level 1. |
| 3.5.6, 3.5.8 Own colour up; flipping is allowed | The clamp's pads rotate. |

## Layout

- **Deck:** a low body. The clamp pulls its load in over the deck, so the robot stays balanced
  when it climbs and is no longer than its body.
- **Legs:** four vertical slides with a swerve wheel each. Free rollers under the nose and the
  middle carry the robot while a pair of wheels is off the floor.
- **Mast:** at the back, two stages. Arms slide forward from it on both sides of the load.
- **Clamp:** two fingers hang down from the arms; each ends in a rotating rubber pad.

## Climbing

1. Extend all legs, drive until the front wheels meet the wall; the nose rollers are over it.
2. Lower until the rollers carry the nose, then retract the front wheels.
3. Drive on until the rear wheels meet the wall; the middle rollers are now over it as well.
4. Retract the rear wheels, drive on, stand up. Going down is the same in reverse.

## Approaches considered

| Approach | For | Against |
|---|---|---|
| **One clamp on a mast, lifting legs (chosen)** | Light, few motors, one tool for everything | One load at a time, apart from a stacked pair |
| A second, small arm for Sky Blocks | Fewer trips | About 6 kg more, more to go wrong |
| Robot arm on a mobile base | Flexible | Heavy; 0.35 m blocks at 1 m reach are hard |
| Tracks | No legs needed | 0.3 m steps do not fit within 0.7 m |

## Open questions

- **For the organisers:** does placing two Earth Blocks together, already stacked, count as placing
  them in order (3.5.2)? If not, the skills place single blocks; the robot is the same.
- **For the organisers:** must a block stand entirely inside its Building Spot? The rules only speak
  of blocks "placed out of" a spot (8.6.2). On the spots along the Level 1 barrier one corner is
  12 mm over the line, because there would otherwise be only 2.5 mm between block and barrier.
- **For Strategy:** the robot cannot flip a Sky Block on Level 2 that is turned square to the field.
  At a corner it can only stand diagonally, and it has to face one side of the block.
- **For Mechanical:** the weight split with the TR, and the joint forces and speeds.

## In the simulation

- It works: stacking a pair, climbing with a load, crowning a tower, flipping and enshrining are
  tested automatically (`test_skills.py` in `symbiote_gazebo`).
- Gripped objects are fixed to the clamp once the fingers have closed on them, because the physics
  engine loses the friction between stacked blocks. **So the simulation does not prove that the
  grip force is enough, nor that the upper block stays on.** Test that with a real clamp early.
- The wheels are frictionless balls and the drive is a limited push, as before.
- The positions of blocks come from the simulator until perception exists.
- There is no TR yet. A stand-in puts objects where the TR would deliver them.
- Skills: deliver (stand-in), grab, place, flip, climb, cancel. Playing a match is a later step.
