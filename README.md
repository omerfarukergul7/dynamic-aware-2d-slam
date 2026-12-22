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

    subgraph P5["Faz 5 — fusion (next)"]
        H["LiDAR /scan"] --> I["dynamic_scan_filter<br/>bbox → LiDAR angle (uses TF)"]
        G --> I
        I --> J["/scan_filtered"]
    end
    B -.TF.-> I

    subgraph P6["Faz 6 — SLAM, two runs"]
        H --> K["Cartographer: raw"]
        J --> L["Cartographer: filtered"]
    end

    subgraph P7["Faz 7 — evaluation"]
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
- [x] **Phase 1.5 — Robot TF**: `base_link → laser/camera_link/imu_link`,
      measured and verified; lives in its own repo,
      [`atlas_robot_description`](https://github.com/omerfaruk7/atlas_robot_description).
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
