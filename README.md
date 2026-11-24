# LiDAR Odometry in ROS 2

A C++ LiDAR odometry for ROS 2 Jazzy, written for the *Advanced Mobile Robotics* exercise. It estimates the 6-DoF pose of an Ouster LiDAR from its point clouds using point-to-plane ICP against a local voxel map. The estimate is shown in RViz next to the ground-truth trajectory.

## Result

![Estimated vs. ground-truth trajectory on dataset 3](images/Screenshot%20trajectory%20dataset3.png)

*Dataset 3, played at `--rate 0.5`. **Red:** estimated trajectory (`/trajectory`). **Green:** ground truth (`/ground_truth`). The colored points are the current preprocessed scan.*

The estimate follows the ground truth closely along the long path on the right. In the looped section on the left, a small offset builds up over time. The odometry has no loop closure, so this drift is not corrected.

## How it works

Each incoming scan (`/ouster/points`) goes through these steps:

1. **Preprocessing** ([point_cloud_utils.cpp](src/st180465/src/point_cloud_utils.cpp)): range filter (1.5–25 m), intensity filter, voxel downsampling (5 cm).
2. **KD-tree with normals** ([kdtree.cpp](src/st180465/src/kdtree.cpp)): a custom KD-tree that splits along the direction of largest spread. Each leaf gets a surface normal from the smallest eigenvector of its covariance.
3. **Scan-to-map ICP** ([lidar_odometry.cpp](src/st180465/src/lidar_odometry.cpp)): point-to-plane ICP that registers the scan directly against the local map in the world frame. Each iteration solves a 6×6 system with Eigen LDLT. Outlier correspondences are rejected with a median + k·MAD threshold. The correspondence search is parallelized with OpenMP.
4. **Local voxel map**: a scan is merged into a hashed voxel map (25 cm voxels) only if ICP converged well enough. The map is pruned to a 15 m radius and its KD-tree is rebuilt only at keyframes. A keyframe is triggered by motion (0.5 m / 5°), by ICP quality, or after a maximum number of frames.
5. **Output** ([odometry_node.cpp](src/st180465/src/odometry_node.cpp)): publishes the TF `odom → os_lidar`, the estimated path, the scan, keyframe markers and the ground-truth path. It also writes the trajectory in TUM format to `estimate.txt`.

## Repository layout

```
ros2_ws/
├── src/
│   ├── st180465/                  # the LiDAR odometry package (main project)
│   │   ├── config/params.yaml     # all tuning parameters + ground-truth path
│   │   ├── config/odometry.rviz   # RViz layout
│   │   ├── launch/odom.launch.py  # starts node (+ RViz)
│   │   ├── include/st180465/      # headers
│   │   ├── src/                   # node, ICP/map, KD-tree, point-cloud utils
│   │   └── scripts/rviz2_clean.sh # starts RViz without snap library paths (VS Code snap workaround)
│   └── point_cloud_processing2/   # small earlier exercise: inspects /ouster/points
├── images/                        # result screenshots
└── debug_tf_and_cloud.py          # helper to check TF / cloud timing while the node runs
```

## Getting started

### Requirements

- Ubuntu with ROS 2 Jazzy
- Eigen3, OpenMP
- The datasets (`.mcap` bags plus `optimized_traj.txt` ground truth). Put them in `data/` in the workspace root. This folder is ignored by git.

### Build

```bash
cd ros2_ws
colcon build --packages-select st180465 --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

Build in `Release`. ICP is much too slow for real-time playback in a debug build.

### Run

Choose the dataset's ground truth in [params.yaml](src/st180465/config/params.yaml):

```yaml
ground_truth_path: ./data/dataset3/optimized_traj.txt
```

The path is relative to the directory you launch from, so start the node from the workspace root:

```bash
ros2 launch st180465 odom.launch.py            # node + RViz
ros2 launch st180465 odom.launch.py rviz:=false  # node only
```

Play the bag in a second terminal:

```bash
ros2 bag play data/dataset3/dataset3.mcap --clock --rate 0.5
```

`--clock` is required because the node uses `use_sim_time`. A rate of 0.5 gives ICP enough time per scan.

### Output

- RViz shows the estimated trajectory (red), the ground truth (green), the current scan and the keyframe markers.
- `estimate.txt` contains the estimated poses in TUM format (`timestamp x y z qx qy qz qw`). You can compare it to the ground truth with tools such as [evo](https://github.com/MichaelGrupp/evo):
  ```bash
  evo_ape tum data/dataset3/optimized_traj.txt estimate.txt -a --plot
  ```

## Parameters

All parameters are in [params.yaml](src/st180465/config/params.yaml). These are the most important ones:

| Parameter | Value | Meaning |
|---|---|---|
| `min_range` / `max_range` | 1.5 / 25.0 m | Range filter |
| `voxel_leaf_size` | 0.05 m | Scan downsampling |
| `icp_max_iterations` | 50 | ICP iteration limit |
| `icp_max_correspondence_dist` | 0.3 m | Max nearest-neighbour distance |
| `icp_outlier_mad_multiplier` | 3.0 | k in median + k·MAD outlier rejection |
| `icp_max_correspondence_points` | 5000 | Points per ICP iteration (limits runtime) |
| `map_voxel_size` / `map_local_radius` | 0.25 m / 15 m | Local map resolution and extent |
| `keyframe_translation_threshold` / `..._rotation_threshold_deg` | 0.5 m / 5° | Keyframe motion triggers |
| `max_frames_threshold` | 15 | Force a keyframe after this many frames |

## License

Apache-2.0, see [LICENSE](src/st180465/LICENSE).
