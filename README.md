# Dynamic-Aware 2D SLAM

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

```
 camera ──► YOLO (ONNX Runtime) ──► person bounding boxes
                                           │
                                           ▼
   lidar ──────────────────────► bbox → LiDAR angle fusion ──► /scan_filtered
                                                                      │
                                                                      ▼
                                                              Cartographer SLAM
```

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
[`atlas_robot_description`](https://github.com/omerfaruk7/atlas_robot_description), not
in this one — it's hardware-specific, not SLAM-specific, and shared with
other projects on the same robot. To build this workspace, clone it and
symlink it into `src/`:

```bash
git clone https://github.com/omerfaruk7/atlas_robot_description.git ~/atlas_robot_description
ln -s ~/atlas_robot_description src/atlas_robot_description
```

## Hardware / software target

- ROS2 Humble
- Jetson-class SBC (aarch64), tested on JetPack R36
- Sensors: LiDAR, RGB camera, IMU, wheel odometry
- [google-cartographer-ros](https://github.com/cartographer-project/cartographer_ros) for SLAM
- YOLO model exported to ONNX, run via ONNX Runtime

## Roadmap

- [x] **Phase 1 — Repo & environment setup**: workspace layout, packages, git.
- [ ] **Phase 2 — rosbag recording**: record lidar + camera + imu + odom while
      a person walks through the mapped space.
- [ ] **Phase 3 — Ground-truth map**: map the empty room once as the
      reference map.
- [ ] **Phase 4 — Person detector**: YOLO → ONNX → ROS2 node publishing
      bounding boxes from the camera.
- [ ] **Phase 5 — Fusion node**: bounding box → LiDAR angle → `/scan_filtered`.
- [ ] **Phase 6 — Cartographer runs**: two SLAM runs (raw scan vs. filtered
      scan) over the same bag.
- [ ] **Phase 7 — Evaluation**: map comparison metrics, README results,
      write-up.

## Building

```bash
cd dynamic-aware-2d-slam
colcon build --symlink-install
source install/setup.bash
```

## Running (filled in as later phases land)

Launch files and usage instructions for recording, detection, fusion, and
SLAM runs will be documented here as each phase is completed.

## Results

Ground-truth vs. raw-scan vs. filtered-scan map comparisons will be added
here in Phase 7, with before/after images and accuracy metrics.
