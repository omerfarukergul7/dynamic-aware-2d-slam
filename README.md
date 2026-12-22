# Dynamic-Aware 2D SLAM

**TL;DR:** Real robot (Jetson Orin Nano, ROS 2 Humble). YOLOv8n→ONNX person
detection fused with 2D LiDAR removes walking people before Cartographer.
Ghost cells 218→197 vs. ground truth; detector runs at 63 ms/frame
(~16 FPS) on CPU.

Filtering moving people out of LiDAR scans — using a camera-based person
detector fused with the LiDAR field of view — before feeding scans into
Cartographer SLAM, to produce cleaner 2D occupancy maps in spaces where
people are walking around during mapping.

## Why

Classic 2D SLAM (e.g. Cartographer) treats every LiDAR return as part of the
static environment. A person walking through the scan during mapping leaves
streaks, ghost walls, and localization drift in the resulting map. This
project detects people in the camera stream, projects their bounding boxes
into the LiDAR's angular field of view, and removes those returns from the
scan *before* it reaches the SLAM backend — producing a map close to the
one you'd get mapping an empty room.

## Pipeline

`camera → YOLOv8n-ONNX → bbox → LiDAR angle (TF) → /scan_filtered → Cartographer → slam_eval`

```mermaid
flowchart TD
    subgraph P1["Faz 1-1.5 — setup (done)"]
        A[Workspace scaffold] --> B["atlas_robot_description:<br/>base_link → laser/camera_link/imu_link TF"]
    end

    subgraph P2["Faz 2-3 — capture (done)"]
        C["rosbag: person walking<br/>(/scan, camera, /bno055/imu_raw, /tf_static)"]
        D["Ground-truth map<br/>(empty room, teleop + Cartographer)"]
    end

    subgraph P4["Faz 4 — perception (done)"]
        E[Camera frame] --> F["person_detector<br/>YOLOv8n via ONNX Runtime"] --> G["Detection2DArray<br/>(bbox + score)"]
    end

    subgraph P5["Faz 5 — fusion (done)"]
        H["LiDAR /scan"] --> I["dynamic_scan_filter<br/>bbox → LiDAR angle (uses TF)"]
        G --> I
        I --> J["/scan_filtered"]
    end
    B -.TF.-> I

    subgraph P6["Faz 6 — SLAM, two runs (done)"]
        H --> K["Cartographer: raw"]
        J --> L["Cartographer: filtered"]
    end

    subgraph P7["Faz 7 — evaluation (done)"]
        D --> M["slam_eval: compare maps"]
        K --> M
        L --> M
        M --> N["Results: metrics + README"]
    end
```

Same bag, same TF tree, two Cartographer runs (raw vs. filtered) — the
only thing that differs between them is whether the person was removed
from the scan before SLAM saw it. `slam_eval` then scores both against
the ground-truth map to show whether the filtering actually helped.

## Repository layout

```
.
├── src/                       # ROS2 (colcon) workspace packages
│   ├── person_detector/       # Camera → YOLO-ONNX → Detection2DArray
│   ├── dynamic_scan_filter/   # Detections + LaserScan → /scan_filtered
│   ├── slam_eval/             # Ground-truth vs. raw vs. filtered map metrics
│   └── atlas_robot_description/ # NOT part of this repo — external dependency,
│                               # symlinked in. See "External dependency" below.
├── config/
│   ├── cartographer/          # Cartographer .lua configs (raw & filtered runs)
│   └── yolo/                  # Model config / class names
├── launch/                    # ROS2 launch files tying the pipeline together
├── scripts/                   # rosbag record/replay helpers
├── bags/                      # Recorded rosbags (gitignored, local only)
├── results/
│   ├── maps/                  # Output maps: ground truth, raw, filtered
│   └── metrics/               # Comparison metrics (slam_eval output)
└── docs/
    └── images/                # Diagrams / screenshots for this README
```

## External dependency: `atlas_robot_description`

The robot's physical TF description (where the LiDAR, camera, and IMU sit
relative to `base_link`) lives in a separate repo,
[`atlas_robot_description`](https://github.com/omerfarukergul7/atlas_robot_description), not
in this one — it's hardware-specific, not SLAM-specific, and shared with
other projects on the same robot. To build this workspace, clone it and
symlink it into `src/`:

```bash
git clone https://github.com/omerfarukergul7/atlas_robot_description.git ~/atlas_robot_description
ln -s ~/atlas_robot_description src/atlas_robot_description
```

## Hardware / software target

- ROS2 Humble
- Jetson-class SBC (aarch64), tested on JetPack R36
- Sensors: LiDAR, RGB camera, IMU, wheel odometry (available, not used here)
- [google-cartographer-ros](https://github.com/cartographer-project/cartographer_ros) for SLAM
- YOLO model exported to ONNX, run via ONNX Runtime

## Roadmap

- [x] **Phase 1 — Repo & environment setup**: workspace layout, packages, git.
- [x] **Phase 1.5 — Robot TF**: `base_link → laser/camera_link/imu_link`,
      measured and verified; lives in its own repo,
      [`atlas_robot_description`](https://github.com/omerfarukergul7/atlas_robot_description).
- [x] **Phase 2 — rosbag recording**: recorded lidar + camera + imu while a
      person walks through the mapped space (robot stationary; no wheel
      odometry is used in this project).
- [x] **Phase 3 — Ground-truth map**: mapped the empty room once (teleop +
      Cartographer) as the reference map.
- [x] **Phase 4 — Person detector**: YOLOv8n → ONNX → ROS2 node publishing
      person bounding boxes from the camera; verified against the recorded
      bag (detection scores up to ~0.88).
- [x] **Phase 5 — Fusion node**: bounding box → LiDAR angle (via TF) →
      `/scan_filtered`; verified only the person's actual angular footprint
      gets blanked, nothing else.
- [x] **Phase 6 — Cartographer runs**: two SLAM runs (raw scan vs. filtered
      scan) over the same bag; filtered map visibly drops the diagonal
      streak of ghost points left by the walking person in the raw map.
- [x] **Phase 7 — Evaluation**: map comparison metrics, README results,
      write-up.

## Building

```bash
cd dynamic-aware-2d-slam
colcon build --symlink-install
source install/setup.bash
```

## Running

Each piece below is a separate node; the usual way to work with them while
developing is replaying the recorded bag rather than driving the real robot.

**1. Bring up the robot's static TF tree:**

```bash
ros2 launch atlas_robot_description static_tf.launch.py
```

**2. Record a bag** (robot stationary, person walking through the scene):

```bash
ros2 bag record -o bags/dynamic_scene_01 \
  /scan /camera/camera/color/image_raw /bno055/imu_raw /tf_static
```

**3. Person detection and scan filtering**, each in its own terminal:

```bash
ros2 run person_detector detector_node --ros-args \
  -p camera_topic:=/camera/camera/color/image_raw \
  -p model_path:=config/yolo/yolov8n.onnx

ros2 run dynamic_scan_filter fusion_node --ros-args \
  -p camera_info_path:=config/camera/color_camera_info.yaml
```

**4. Cartographer**, pointed at either the raw or the filtered scan:

```bash
ros2 launch launch/cartographer.launch.py scan_topic:=/scan            # raw run
ros2 launch launch/cartographer.launch.py scan_topic:=/scan_filtered   # filtered run
```

Then play the bag into whichever pipeline is listening, and save the result:

```bash
ros2 bag play bags/dynamic_scene_01
ros2 run nav2_map_server map_saver_cli -f results/maps/raw   # or .../filtered
```

**5. Compare against ground truth:**

```bash
ros2 run slam_eval compare_maps \
  --ground-truth results/maps/ground_truth.yaml \
  --raw results/maps/raw.yaml \
  --filtered results/maps/filtered.yaml \
  --output results/metrics/comparison.json
```

## Results

Three Cartographer runs over the same recording (robot stationary, one
person walking through the scene): a **ground truth** map of the empty room
(robot driven around by teleop beforehand), a **raw** map fed the
unmodified `/scan`, and a **filtered** map fed `/scan_filtered` with the
person's LiDAR returns removed.

| Ground truth | Raw `/scan` | Filtered `/scan_filtered` |
|---|---|---|
| ![ground truth map](docs/images/map_ground_truth.png) | ![raw map](docs/images/map_raw.png) | ![filtered map](docs/images/map_filtered.png) |

The raw map's diagonal streak of scattered points (bottom-left) traces the
person's walking path -- exactly the kind of ghost obstacle this project
exists to remove. The filtered map visibly thins it out.

`compare_maps` converts each map's cells to world coordinates (the three
runs produce differently sized/positioned grids, since Cartographer trims
each map to whatever area it actually observed) and compares them against
ground truth cell-by-cell:

| Metric | Raw | Filtered | Change |
|---|---|---|---|
| Ghost cells (free in ground truth, marked occupied here) | 218 | 197 | **-9.6%** |
| Ghost rate (ghost cells / all ground-truth-free cells compared) | 0.70% | 0.44% | -37% (caveat below) |
| Cell agreement accuracy | 95.3% | 96.7% | +1.4 pp |
| Occupied-class IoU | 2.0% | 1.6% | see caveat below |

Ghost rate denominators differ because each Cartographer run covers a
slightly different area (32,500 vs. 46,500 compared cells), so its -37%
drop isn't directly comparable to the -9.6% drop in raw ghost-cell count;
**the raw ghost-cell count (218 → 197) is the like-for-like comparison**
and the headline number for this project.

`miss_rate` (real walls present in ground truth but not seen here) is
~97-98% for both maps, and occupied-class IoU is correspondingly low for
both -- neither is a meaningful signal in this comparison: the robot
stayed stationary for this recording while the ground-truth map was
captured by driving around, so raw/filtered only ever observed a small,
near-field slice of the ground-truth map's total occupied area, and most
of ground truth's walls sit far outside that slice entirely. IoU and
miss_rate are reported for completeness, but the metric that actually
isolates this project's effect is the ghost-cell count: both maps
observed the *same* physical footprint from the *same* stationary vantage
point, and differ only in whether the walking person's LiDAR returns were
removed before reaching Cartographer.

### Inference performance (Jetson Orin Nano, ONNX Runtime CPU)

Measured directly against the recorded bag (150 frames, steady state, no
ROS messaging overhead -- pure decode + preprocess + inference + postprocess):

| Stage | Mean | Median | Max |
|---|---|---|---|
| Image decode | 0.1 ms | 0.1 ms | 2.5 ms |
| Preprocess (resize + normalize) | 1.8 ms | 1.5 ms | 5.7 ms |
| ONNX Runtime inference (YOLOv8n, 320×320) | 60.8 ms | 57.3 ms | 138.8 ms |
| Postprocess (NMS) | 0.2 ms | 0.2 ms | 0.6 ms |
| **Total end-to-end** | **63.0 ms** | **59.3 ms** | **141.0 ms** |

**~15.9 FPS** in isolation. Inference dominates the budget, as expected for
a CPU-only embedded deployment. Under the full live pipeline (detector +
fusion node + Cartographer all running at once, sharing this board's 4
CPU cores and ~3.5 GB usable RAM) throughput drops to roughly 4-8 Hz due to
resource contention between those processes -- not a flaw in the model
itself, but a real constraint of running all three stages concurrently on
a single small-RAM board. Worth noting given the point of using a "nano"
model at reduced (320×320) resolution in the first place.

## Limitations

Written down honestly rather than glossed over:

- **Robot was stationary during the recorded scenario.** Only the person
  moved; the robot did not drive while mapping. This keeps the raw-vs-filtered
  comparison clean (identical trajectory, only the scan content differs) but
  means the resulting maps cover a small, near-field area compared to the
  ground-truth map (captured separately by driving around) -- hence the low
  IoU and high miss_rate figures above. A moving-robot scenario is the
  natural next test (see below).
- **No wheel odometry.** This robot's encoder-based odometry wasn't wired
  into this project; Cartographer relies on LiDAR scan matching plus IMU
  alone. This is fine for a largely stationary or slow-moving robot but
  would need real odometry (or more tuning of the scan matcher) for faster
  or more aggressive motion.
- **Tested with a single person, one recording.** The fusion logic handles
  multiple simultaneous detections (each gets its own angular wedge), but
  it has only been verified against one bag with one person walking through
  a single, fairly open indoor space.
- **Fusion assumes the full depth range behind a bounding box is the
  person.** The bbox-to-angle projection blanks the entire angular wedge at
  all ranges, rather than using the camera's depth stream to blank only the
  person's actual distance. A real wall directly behind a detected person,
  within the same angular wedge, would also get blanked. Using the
  RealSense's depth stream to bound the blanked range as well as the angle
  is the natural refinement.
- **No ONNX Runtime GPU/TensorRT execution provider.** Inference runs on
  CPU only (see benchmark above); the Jetson's GPU is available but unused
  in this project.

## Next steps

- Re-run the comparison with the robot actually driving during the dynamic
  scene, to get a ground-truth-comparable map coverage and a cleaner IoU
  signal.
- Test with multiple people, and with non-person moving objects (a pet,
  a cart) to see how the camera-only "person" class assumption breaks down.
- Add TensorRT (or ONNX Runtime's TensorRT/CUDA execution provider) to cut
  the ~61 ms/frame CPU inference time and free up CPU headroom for the
  other nodes running concurrently.
- Bound the blanked wedge by depth (RealSense depth stream), not just angle,
  so a real wall behind a person isn't also removed from the scan.
- Investigate behavior around reflective or glass surfaces, which are a
  known failure mode for both the LiDAR and the depth camera independently
  of this project's filtering logic.
