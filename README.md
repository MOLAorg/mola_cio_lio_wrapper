# mola_cio_lio_wrapper

A [MOLA](https://github.com/MOLAorg/mola) wrapper around
[CIO-LIO](https://github.com/Cionix90/cio_lio) (Covariance Informed Optimization
LiDAR-Inertial Odometry) that mimics the interface of
[`mola-lidar-odometry-cli`](https://docs.mola-slam.org/latest/mola_lo_apps.html#mola-lidar-odometry-cli),
so CIO-LIO can be run on any MOLA-supported dataset for comparison against other
LiDAR odometry methods.

**Upstream:** [Cionix90/cio_lio](https://github.com/Cionix90/cio_lio) at commit
`3083a51293d3d01a426846fd475d25a8ef3f6274` (2026-11-29), vendored **unmodified** under
`third_party/` together with Bonxai's core headers and Sophus 1.24.6 (see
`THIRD_PARTY_NOTICES.md` for versions and licenses).

**Status:** research wrapper, used for cross-method benchmarking.

## What this provides

1. **`ciolio::Driver`** (`core/`): a ROS-free, MOLA-free front end of upstream's own
   ROS-free libraries (`cio_lio_map`, `cio_lio_core`, vendored unmodified under
   `third_party/cio_lio/`). It feeds them as upstream's offline `cio_lio_bench` does:
   IMU samples are buffered, and each scan is registered with exactly the samples older
   than its latest point. Its header is plain C++17; upstream's C++20 stays inside the
   static library.
2. **`mola::CioLioOdometry`**: an online module loadable from a `mola-cli` YAML
   (`type: mola::CioLioOdometry`), publishing localization and map updates and drawing
   the trajectory and local map in the MOLA GUI. A scan waits until the IMU stream passes
   its latest point (or until `max_imu_wait` seconds of newer data show the IMU is not
   coming), then goes to a single-thread **FIFO** worker: no scan is ever dropped, and an
   IMU stream that ends before the LiDAR one cannot stall it.
3. **`mola-cio-lio-cli`**: an offline CLI that feeds one observation at a time and waits
   until the module is idle, so no scan is dropped. Same flags as the other wrappers
   (`--input-rosbag2`, `--input-rosbag1`, `--input-kitti-seq`, `--input-rawlog`,
   `--lidar-topic`, `--imu-topic`, `--output-tum-path`, `--synthetic-imu`). It prints a
   `CIOLIO_STATS` line at the end (scans, per-scan wall and CPU time, peak RSS).

## Build

```bash
cd ~/ros2_ws
source /opt/ros/lyrical/setup.bash
source install/setup.bash
colcon build --symlink-install --packages-select mola_cio_lio_wrapper --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

Dependencies: Eigen, oneTBB, MRPT and MOLA. Sophus and Bonxai are vendored.

## Usage

```bash
# FoMo (ROS 2 bag):
mola-cio-lio-cli -c pipelines/ciolio-fomo.yaml \
  --input-rosbag2 /path/to/rosbag2.mcap \
  --lidar-topic /robosense/points --imu-topic /vectornav/imu \
  --output-tum-path out.tum

# KITTI (synthetic IMU, not a LIO test):
KITTI_BASE_DIR=/path/to/kitti mola-cio-lio-cli -c pipelines/ciolio-kitti.yaml \
  --input-kitti-seq 00 --output-tum-path out.tum

# Live, through mola-cli (see the header of the launch file):
MOLA_INPUT_ROSBAG2=... MOLA_LIDAR_TOPIC=... MOLA_IMU_TOPIC=... \
  mola-cli mola-cli-launchs/cio_lio_from_rosbag2.yaml
```

## Parameters (`pipelines/*.yaml`)

- CIO-LIO's own parameters, by upstream's names (`lio_config_fields.hpp`), at the top
  level: `deskew`, `min_range`, `max_range`, `initialization_phase`, `max_num_threads`,
  ... Absent ones keep upstream's standard configuration. An unknown name is an error.
- `imu_pose_in_lidar` (T_lidar_imu) and `baselink2lidar_pose_str` (T_base_lidar), in
  MOLA's `x y z yaw_deg pitch_deg roll_deg` convention: same keys as the DLIO, Fast-LIO2,
  GLIM and EllipseLIO wrappers. CIO-LIO runs with the LiDAR as its `base_frame`, so its
  range gates are measured from the sensor; the reported pose is `base_link`'s.
- `ignore_point_timestamps`: every point takes the scan time (for clouds the dataset
  already motion-compensated, e.g. GrandTour).
- `lidar_time_offset`: seconds added to every LiDAR timestamp (default 0), for clouds
  stamped at another instant than the sweep start their per-point times count from (e.g.
  at its end, or when published).
- `scan_log_file`: optional per-scan CSV (time, wall/CPU ms, IMU samples, points, map
  cells, and with the CMake option `CIOLIO_STAGE_TIMING` (default ON) upstream's per-stage
  diagnostics: clip, indexing with de-skew, ICP, covariance and map update times, ICP
  iterations and keypoints). The option compiles upstream with
  `CIO_LIO_ENABLE_DEBUG_TOPICS`, as its benchmark builds do; the trajectory is
  byte-identical either way.
- `imu_sensor_label` (default `imu`, env `CIOLIO_IMU_LABEL`) and the CLI's
  `--synthetic-imu-label`: give the synthetic IMU a label of its own to replace a real IMU
  stream with a stationary one (an ablation of the IMU prediction).

Per-dataset choices, all documented in each pipeline file:

| pipeline | deskew | initialization_phase | other |
|---|---|---|---|
| `ciolio-oxford-spires.yaml` | true | **false** (upstream's own Oxford preset: the handheld rig starts moving) | |
| `ciolio-grandtour.yaml` | false (undistorted clouds) | true | IMU extrinsic from `GRANDTOUR_IMU_POSE_IN_LIDAR` |
| `ciolio-fomo.yaml` | true | true | |
| `ciolio-kitti.yaml` | false (no point times) | true | `map_young_cell_fallback: true` |
| `ciolio-vbr.yaml` | true | true | |
| `ciolio-odyssey.yaml` | true | true | |
| `ciolio-newer-college.yaml` | true | true | 2020 collection |
| `ciolio-tiers.yaml` | true | true | Ouster OS0 |
| `ciolio-conslam.yaml` | true | true | |
| `ciolio-botanic.yaml` | true | true | Velodyne; trajectory reported in the IMU frame |
| `ciolio-botanic-livox.yaml` | true | true | Livox; trajectory reported in the IMU frame |
| `ciolio-citrusfarm.yaml` | no effect (no point times) | true | trajectory reported in the IMU frame |
| `ciolio-geode-alpha.yaml` | true | true | Velodyne device; trajectory reported in the IMU frame |
| `ciolio-geode-beta.yaml` | true | true | Ouster device; trajectory reported in the IMU frame |
| `ciolio-geode-gamma.yaml` | true | true | Livox device; trajectory reported in the IMU frame |
| `ciolio-hilti2022.yaml` | true | true | trajectory reported in the IMU frame; see the limitations below |
| `ciolio-newer-college-2021.yaml` | true | true | 2021 collections (OS0-128 + Alphasense IMU) |
| `ciolio-ntu-viral.yaml` | true | true | horizontal LiDAR; `lidar_time_offset` -0.11 s; trajectory reported in the profile's base_link |
| `ciolio-mcd.yaml` | true | true | both rigs, IMU extrinsic from `MCD_IMU_POSE_IN_LIDAR`; `lidar_time_offset` -0.1 s |

## Known limitations

- **Start-up.** CIO-LIO estimates gravity and IMU biases once, from the first scan
  interval, assuming the platform is at rest, and never re-estimates the biases. A moving
  start biases every later prediction (`initialization_phase: false` avoids it).
- **IMU-less datasets.** Map cells only take part in the ICP after `map_min_scans` (5)
  insertions, and a scan is inserted only after the pose moved 0.2 m. With a stationary
  synthetic IMU the prediction never moves, so the map never matures and the odometry
  stays at the origin forever. `map_young_cell_fallback: true` (an upstream experimental
  option) breaks this; the KITTI pipeline sets it. KITTI results are not a LIO test.

- **LiDAR time gaps.** Upstream rejects a scan more than 3 s away from the previous one,
  and its reference time then never advances, so the odometry stops for good at the first
  gap over 3 s in the LiDAR stream. The wrapper also drops scans older than the last
  registered one (counted as `scans_out_of_order` in the CLI's `CIOLIO_STATS` line).
  The time of a scan is the latest time among its valid returns: missing returns
  (all-zero points) may carry a time from outside the sweep, so they do not count and
  the wrapper clamps their time into the sweep.
- **Hilti 2022.** `ciolio-hilti2022.yaml` runs, but on the one sequence tried (exp18)
  upstream's standard configuration ends about three times less accurate than the
  other odometries, and none of the parameter variations tried recovered it.

## Notes

- Upstream code is unmodified; see `THIRD_PARTY_NOTICES.md` for versions and licenses
  (CIO-LIO Apache-2.0 with MIT parts from RKO-LIO and KISS-ICP, Bonxai MPL-2.0, Sophus
  MIT).
- `ciolio::Driver` biases its internal clock by 1 s: upstream reads a zero time as "no
  scan received yet", which a sequence-relative clock (KITTI) would hit.
