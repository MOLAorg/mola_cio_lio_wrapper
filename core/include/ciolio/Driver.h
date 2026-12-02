/*               _
 _ __ ___   ___ | | __ _
| '_ ` _ \ / _ \| |/ _` | Modular Optimization framework for
| | | | | | (_) | | (_| | Localization and mApping (MOLA)
|_| |_| |_|\___/|_|\__,_| https://github.com/MOLAorg/mola

 Copyright (C) 2026, Jose Luis Blanco-Claraco
 SPDX-License-Identifier: GPL-3.0
 See LICENSE for full license information.
 See THIRD_PARTY_NOTICES.md: drives CIO-LIO (third_party/cio_lio),
 copyright Jacopo Cioni, a fork of RKO-LIO by Meher V.R. Malladi.
*/

/**
 * @file   Driver.h
 * @brief  ROS-free, MOLA-free front end of the vendored CIO-LIO odometry.
 *
 * Plain C++17 types only, so that the MOLA module (C++17) can use it while
 * the vendored upstream libraries build as C++20 behind it.
 */
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace ciolio
{
/** One IMU reading, in the IMU frame (m/s^2, rad/s), absolute time [ns]. */
struct ImuSample
{
  int64_t t_ns = 0;
  Eigen::Vector3d acc = Eigen::Vector3d::Zero();
  Eigen::Vector3d gyro = Eigen::Vector3d::Zero();
};

/** One LiDAR scan in the LiDAR frame, with the absolute time [ns] of each
 * point. With no per-point times, every point carries the scan time. */
struct Scan
{
  std::vector<Eigen::Vector3d> points;
  std::vector<int64_t> t_ns;

  /** Latest point time: what the odometry stamps the scan with. */
  int64_t endTime() const;
};

/** A pose of the LiDAR in the odometry world frame, at a time [ns]. */
struct StampedPose
{
  int64_t t_ns = 0;
  Eigen::Isometry3d world_from_lidar = Eigen::Isometry3d::Identity();
};

/** What the odometry returns for one scan. */
struct ScanResult
{
  /** False if the scan could not be registered (see error). */
  bool ok = false;
  std::string error;

  /** The scan's latest point time [ns]. */
  int64_t t_ns = 0;

  /** Poses the odometry committed while processing this scan, from its own
   * trajectory record. Usually one, stamped at t_ns. With the
   * initialization phase the first scan commits none and the second one
   * commits two: the first scan's, once the gravity direction is known. */
  std::vector<StampedPose> poses;

  /** Whether this scan entered the map (viewpoint gate). */
  bool mapped = false;

  /** IMU samples consumed for this scan interval. */
  size_t imu_samples = 0;

  /** Points kept after range clipping and voxel downsampling. */
  size_t points_filtered = 0;

  /** Map cells after this scan. */
  size_t map_cells = 0;

  /** Wall-clock and process CPU time spent registering this scan [ms]. */
  double wall_ms = 0;
  double cpu_ms = 0;

  /** Per-stage diagnostics from upstream (CIOLIO_STAGE_TIMING builds, else
   * zero): wall-clock ms of the range clip, the voxel indexing with de-skew,
   * the ICP, the pose covariance and the map update; ICP iterations, ICP
   * keypoints and map input points. */
  double clip_ms = 0;
  double index_ms = 0;
  double icp_ms = 0;
  double cov_ms = 0;
  double map_update_ms = 0;
  int icp_iterations = 0;
  size_t keypoints = 0;
};

/** Configuration of the driver: CIO-LIO's own parameters, by their upstream
 * names (lio_config_fields.hpp), plus the two sensor extrinsics. */
struct DriverConfig
{
  /** name -> value (as text), e.g. {"min_range","1.0"}. Unknown names throw. */
  std::map<std::string, std::string> lio_params;

  /** Pose of the IMU in the LiDAR frame (T_lidar_imu). The odometry runs in
   * the LiDAR frame: CIO-LIO's base_frame is the LiDAR, so that its range
   * gates are measured from the sensor. */
  Eigen::Isometry3d lidar_from_imu = Eigen::Isometry3d::Identity();
};

/** Feeds CIO-LIO the way upstream's own offline bench does: IMU samples are
 * buffered, and a scan is registered with exactly the buffered samples older
 * than its latest point.
 *
 * Thread safety: addImu() and lastImuTime() may be called from any thread,
 * concurrently with processScan(); processScan() itself must be called from
 * one thread at a time, in scan order. */
class Driver
{
public:
  explicit Driver(const DriverConfig & cfg);
  ~Driver();

  Driver(const Driver &) = delete;
  Driver & operator=(const Driver &) = delete;

  /** Upstream parameter names accepted in DriverConfig::lio_params. */
  static std::vector<std::string> parameterNames();

  /** The effective CIO-LIO parameters, one "name: value" per line. */
  std::string describeConfig() const;

  void addImu(const ImuSample & s);

  /** Time of the newest IMU sample [ns], or INT64_MIN if none yet. */
  int64_t lastImuTime() const;

  /** Registers one scan. Never throws: a failure is reported in the result,
   * and the odometry stays usable for the next scan. */
  ScanResult processScan(const Scan & scan);

  /** Current local map (cell means), in the odometry world frame. */
  std::vector<Eigen::Vector3f> localMapPoints() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace ciolio
