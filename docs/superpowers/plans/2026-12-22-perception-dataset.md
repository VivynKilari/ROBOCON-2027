# Perception dataset Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** `ros2 run symbiote_perception make_dataset` renders a labelled YOLO dataset from the Gazebo arena.

**Architecture:** Pure Python parts (classes, sampling, labels, splitting, statistics) are kept apart from the Gazebo part
(world file, transport, rendering) so they can be unit tested. A generated world holds the static arena, labelled objects,
distractors, lights and a free camera rig; the script moves things with `set_pose_vector`, sets lights with `light_config`, waits
for fresh pictures and writes files.

**Tech Stack:** Python 3, gz-transport/gz-msgs Python bindings (Gazebo Sim 10), NumPy, OpenCV, ament_cmake_python, pytest.

**Spec:** `docs/superpowers/specs/2026-12-22-perception-dataset-design.md`

## Global Constraints
- Classes: 0 earth_red, 1 earth_blue, 2 sky, 3 mustika, 4 building_spot. Gazebo labels are class + 1 (0 = background).
- Image 848 x 480, horizontal FOV 1.204 rad, depth 0.3 to 10 m; robot camera 0.35 m ahead of and 0.21 m above base_link.
- Split 70/20/10 by scene, 4 views per scene; one seed reproduces everything.
- Drop a box under 12 px on a side, or with less than 25 % of its full box showing its class.
- Depth: 16-bit PNG in millimetres, 0 = no reading.
- ROS 2 Python style (flake8, pep257, single quotes, 99 chars); tests must not disturb another running simulation
  (own `GZ_PARTITION`).

## Review Focus
- Nothing of a class in view: the label file must exist and be empty (YOLO treats it as background). Test in Task 1.
- Box partly outside the picture: clip to the image before converting; never write values outside 0..1. Test in Task 1.
- Two same-class objects overlapping: the visibility test uses pixels of that class inside the box, so it may over-count;
  documented in the README, not fixed.
- Gazebo slow to start or dead: the script must time out with a clear message, not hang. Test in Task 3.
- Output folder already holds a dataset: refuse unless `--overwrite`. Test in Task 3.

---

### Task 1: Pure parts

**Files:** Create `src/symbiote_perception/symbiote_perception/{__init__.py,dataset/__init__.py,dataset/labels.py,dataset/scene.py}`,
`src/symbiote_perception/test/test_dataset.py`; modify package CMakeLists.txt and package.xml (ament_cmake_python, pytest).

**Interfaces (produced):**
- `labels.CLASSES: tuple[str, ...]`
- `labels.yolo_line(cls: int, box: tuple[float, float, float, float], width: int, height: int) -> str | None` (box = x0, y0, x1, y1
  in pixels; clipped; None if under 12 px)
- `labels.visible_enough(class_pixels: int, full_box: tuple) -> bool` (>= 25 % of the full box's area)
- `labels.split_of(scene: int, seed: int) -> str` ('train', 'val' or 'test'; 70/20/10 over many scenes)
- `labels.balance(label_files: Iterable[Path]) -> dict[str, int]`
- `scene.Layout` (dataclass: poses of moved objects by model name, camera poses, lights), `scene.sample(rng: random.Random, names:
  dict[str, list[str]]) -> Layout`. Poses are (x, y, z, roll, pitch, yaw). Robot poses must satisfy `field.free(...)`-style checks
  using the arena's level geometry; moved objects never overlap (footprints >= 0.02 m apart) and rest on the floor, a Level top,
  a Building Spot or another block.

- [ ] Tests: `test_yolo_line_is_normalised`, `test_box_is_clipped`, `test_small_box_dropped`, `test_visibility_threshold`,
  `test_split_is_by_scene_and_close_to_70_20_10` (10 000 scenes within 2 %), `test_sample_is_reproducible`,
  `test_moved_objects_do_not_overlap`, `test_robot_camera_height`, `test_sky_on_one_of_six_faces`.
- [ ] Run, see them fail; implement; run, see them pass; commit.

### Task 2: Dataset world

**Files:** Create `src/symbiote_perception/symbiote_perception/dataset/world.py`; modify
`src/symbiote_gazebo/scripts/generate_world.py` only to expose the model builders as importable functions with an option for static
blocks and label plugins (the normal world file must stay byte for byte the same).

**Interfaces:** `world.write(path: Path, distractors: int = 12, lights: int = 4) -> dict[str, list[str]]` returns model names by group
(`earth_red`, `earth_blue`, `sky`, `mustika`, `distractor`, `light`).

- [ ] Tests: `test_normal_world_unchanged` (regenerate and compare with the committed world), `test_dataset_world_labels`
  (every block, the Mustika and every Building Spot visual has the right label; distractors have none), `test_rig_has_four_cameras`.
- [ ] Implement, pass, commit.

### Task 3: Renderer and command

**Files:** Create `dataset/render.py`, `scripts/make_dataset`; test `test/test_make_dataset.py` (renders 8 scenes headless).

**Interfaces:** `make_dataset --count N --out DIR --seed S [--overwrite] [--views 4]`. Writes `images/{split}/*.png`,
`depth/{split}/*.png`, `labels/{split}/*.txt`, `data.yaml`, `stats.json` (sizes, class balance per split, seed, time taken).

- [ ] Tests: `test_small_dataset` (32 images, labels parse, every class seen at least once, depth in range), `test_refuses_to_overwrite`,
  `test_times_out_without_gazebo`.
- [ ] Implement (sync: wait until RGB, depth, both box cameras and segmentation have a stamp later than the move), pass, commit.

### Task 4: Full dataset and README

- [ ] Generate 6000 images; check a sample of pictures with boxes drawn.
- [ ] README section in `src/symbiote_perception/README.md` (size, balance from `stats.json`, how it is made, augmentation plan,
  limits); update main README status table.
- [ ] colcon build, colcon test, flake8/pep257; commit.
