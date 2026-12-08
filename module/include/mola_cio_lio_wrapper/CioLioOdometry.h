/*               _
 _ __ ___   ___ | | __ _
| '_ ` _ \ / _ \| |/ _` | Modular Optimization framework for
| | | | | | (_) | | (_| | Localization and mApping (MOLA)
|_| |_| |_|\___/|_|\__,_| https://github.com/MOLAorg/mola

 Copyright (C) 2026, Jose Luis Blanco-Claraco
 SPDX-License-Identifier: GPL-3.0
 See LICENSE for full license information.
 See THIRD_PARTY_NOTICES.md: wraps CIO-LIO (third_party/cio_lio),
 copyright Jacopo Cioni, a fork of RKO-LIO by Meher V.R. Malladi.
*/

/**
 * @file   CioLioOdometry.h
 * @brief  MOLA front-end module wrapping the CIO-LIO algorithm
 */
#pragma once

#include <mola_kernel/GuiWidgetDescription.h>
#include <mola_kernel/interfaces/FrontEndBase.h>
#include <mola_kernel/interfaces/LocalizationSourceBase.h>
#include <mola_kernel/interfaces/MapSourceBase.h>
#include <mrpt/core/WorkerThreadsPool.h>
#include <mrpt/poses/CPose3DInterpolator.h>
#include <mrpt/viz/CSetOfLines.h>

#include <atomic>
#include <cstdint>
#include <deque>
#include <fstream>
#include <limits>
#include <memory>
#include <mutex>
#include <regex>
#include <string>
#include <utility>

namespace ciolio
{
class Driver;
struct ScanResult;
}  // namespace ciolio

namespace mola
{
/** MOLA online front-end wrapping the CIO-LIO LiDAR-inertial odometry
 * (see `ciolio::Driver` and the vendored upstream code in `third_party/`).
 *
 * Consumes `mrpt::obs::CObservationPointCloud` (LiDAR) and
 * `mrpt::obs::CObservationIMU` (IMU) observations and publishes live
 * localization and map updates via `LocalizationSourceBase`/`MapSourceBase`,
 * and draws the trajectory and local map in the MOLA GUI if there is one.
 *
 * A scan is registered only once the IMU stream has passed its latest point
 * (as upstream's own offline bench does), or once newer data shows the IMU
 * is not coming (`max_imu_wait`). Scans are processed in FIFO order on one
 * worker thread: none is ever dropped, so a slow CPU makes a live run lag
 * behind rather than skip scans. The offline CLI feeds one observation at a
 * time and waits for `isBusy()` to clear before the next one.
 *
 * \ingroup mola_cio_lio_wrapper_grp
 */
class CioLioOdometry : public FrontEndBase, public LocalizationSourceBase, public MapSourceBase
{
  DEFINE_MRPT_OBJECT(CioLioOdometry, mola)

public:
  CioLioOdometry();
  ~CioLioOdometry() override;

  // ExecutableBase
  void spinOnce() override;
  void onQuit() override;

  // RawDataConsumer
  void onNewObservation(const mrpt::obs::CObservation::ConstPtr & o) override;

  /** True while the LiDAR worker still has a scan queued or running. */
  bool isBusy() const;

  /** Sends the scans still waiting for IMU coverage to the worker, e.g. at
   * the end of a dataset whose IMU stream ends before the LiDAR one. */
  void flushPendingScans();

  /** Trajectory accumulated so far, in the output frame (`base_link`, or
   * the LiDAR when `baselink2lidar_pose_str` is the identity). */
  mrpt::poses::CPose3DInterpolator estimatedTrajectory() const;

  /** Totals over the run, for logs and benchmarks. */
  struct RunStats
  {
    size_t scans_ok = 0;
    size_t scans_failed = 0;
    /// Scans older than one already registered (e.g. a stale first message).
    size_t scans_out_of_order = 0;
    double wall_ms_sum = 0;
    double cpu_ms_sum = 0;
    double wall_ms_max = 0;
  };
  RunStats runStats() const;

  /** The pose this module reports, from the LiDAR pose CIO-LIO estimates:
   *   T_w_base = T_w_lidar . T_base_lidar^-1
   * @param worldFromLidar      what CIO-LIO estimates, `T_w_lidar`.
   * @param lidarPoseInBaseLink `T_base_lidar`, YAML `baselink2lidar_pose_str`.
   */
  static mrpt::poses::CPose3D worldFromBaseLink(
    const mrpt::poses::CPose3D & worldFromLidar, const mrpt::poses::CPose3D & lidarPoseInBaseLink);

protected:
  void initialize_frontend(const Yaml & cfg) override;

private:
  void onLidarObservation(const mrpt::obs::CObservation::ConstPtr & o);
  void onImuObservation(const mrpt::obs::CObservation::ConstPtr & o);
  void dispatchReadyScans(int64_t nowNs);
  /// Sends a pending scan to the worker, unless it is older than the last
  /// one sent: the odometry needs its scans in time order.
  void dispatchScan(int64_t endNs, const mrpt::obs::CObservation::ConstPtr & o);
  void enqueueScan(const mrpt::obs::CObservation::ConstPtr & o);
  void processLidarScan(mrpt::obs::CObservation::ConstPtr o);
  void processLidarScanImpl(const mrpt::obs::CObservation::ConstPtr & o);
  void publishOutput(const ciolio::ScanResult & r);
  void shutdownCleanup();

  // --- GUI / 3D scene visualization (mola_viz / mola_viz_imgui) ---
  void updateVisualization(const mrpt::poses::CPose3D & pose, const ciolio::ScanResult & r);
  void updateVisualizationPath(const mrpt::poses::CPose3D & pose);
  void updateVisualizationLocalMap();
  void internalBuildGUI();

  std::regex lidar_sensor_label_regex_{"lidar"};
  std::regex imu_sensor_label_regex_{"imu"};

  /// T_lidar_imu: pose of the IMU in the LiDAR frame.
  mrpt::poses::CPose3D imu_pose_in_lidar_;

  /// T_base_lidar: pose of the LiDAR in `base_link`. Identity when the LiDAR
  /// itself is the reference frame.
  mrpt::poses::CPose3D baselink_pose_of_lidar_;

  /// Name of the frame the reported pose lands in.
  std::string output_frame_id_ = "lidar";

  /// Every point takes the scan time, whatever its own stamp says: for clouds
  /// already motion-compensated by the dataset.
  bool ignore_point_timestamps_ = false;

  /// Constant correction [s] added to every LiDAR timestamp, for a LiDAR whose
  /// stamps are consistently late or early against the IMU (e.g. clouds
  /// stamped at the end of the sweep while their per-point times count from
  /// its start).
  double lidar_time_offset_ = 0.0;

  /// Longest wait [s] for the IMU to cover a scan, measured on the data
  /// clock (the newest observation's time), before registering it anyway.
  double max_imu_wait_ = 0.5;

  std::unique_ptr<ciolio::Driver> driver_;

  /// Scans waiting for the IMU stream to pass their latest point:
  /// (scan end time [ns], observation).
  std::deque<std::pair<int64_t, mrpt::obs::CObservation::ConstPtr>> pending_scans_;
  std::mutex pending_mtx_;
  /// End time of the last scan sent to the worker [ns] (under pending_mtx_).
  int64_t last_dispatched_end_ = std::numeric_limits<int64_t>::min();

  /// FIFO, never drop-old: every queued scan is processed.
  mrpt::WorkerThreadsPool worker_lidar_{1, mrpt::WorkerThreadsPool::POLICY_FIFO, "ciolio_lidar"};
  std::atomic_int tasks_in_flight_{0};
  std::atomic_bool shutdown_cleanup_done_{false};

  mutable std::mutex trajectory_mtx_;
  mrpt::poses::CPose3DInterpolator trajectory_;
  RunStats stats_;

  /// As `mola::LidarOdometry`'s `estimated_trajectory` block, so that
  /// mola-cli can save the trajectory at exit.
  bool save_trajectory_to_file_ = false;
  std::string trajectory_output_file_;

  /// Optional CSV with one line per scan (time, wall/CPU ms, IMU samples,
  /// points, map cells, status). Written from the worker thread only.
  std::string scan_log_file_;
  std::ofstream scan_log_;

  struct VisualizationParams
  {
    std::atomic_bool show_trajectory{true};
    std::atomic_bool show_localmap{true};
    std::atomic_bool camera_follows_vehicle{true};

    float current_pose_corner_size = 1.0f;
    float local_map_point_size = 2.0f;

    /// Scans between local map viz refreshes (the costliest viz step).
    int map_update_decimation = 10;
  } visualization_params_;

  /// Touched only from the LiDAR worker thread.
  mrpt::viz::CSetOfLines::Ptr gl_estimated_path_;
  int map_viz_update_counter_ = 0;
  bool gui_created_ = false;

  struct Gui
  {
    mola::gui::LiveString::Ptr lbStatus;
  } gui_;
};

}  // namespace mola
