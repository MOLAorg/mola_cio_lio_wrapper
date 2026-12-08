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
 * @file   CioLioOdometry.cpp
 * @brief  MOLA front-end module wrapping the CIO-LIO algorithm
 */
#include "CioLioOdometry_Adapters.h"
//
#include <ciolio/Driver.h>
#include <mola_cio_lio_wrapper/CioLioOdometry.h>
#include <mola_kernel/interfaces/VizInterface.h>
#include <mola_yaml/yaml_helpers.h>
#include <mrpt/core/lock_helper.h>
#include <mrpt/img/color_maps.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/viz/CPointCloudColoured.h>
#include <mrpt/viz/CSetOfObjects.h>
#include <mrpt/viz/stock_objects.h>

#include <algorithm>
#include <chrono>
#include <iomanip>
#include <sstream>
#include <thread>

namespace mola
{
IMPLEMENTS_MRPT_OBJECT(CioLioOdometry, FrontEndBase, mola)

namespace
{
/// Longest time [s] the module waits at shutdown for the queued scans.
constexpr double kMaxShutdownWaitSeconds = 30.0;

/// Parses "x y z yaw_deg pitch_deg roll_deg".
mrpt::poses::CPose3D parsePose6D(const std::string & s)
{
  std::istringstream iss(s);
  double x = 0;
  double y = 0;
  double z = 0;
  double yaw = 0;
  double pitch = 0;
  double roll = 0;
  if (!(iss >> x >> y >> z >> yaw >> pitch >> roll)) {
    THROW_EXCEPTION_FMT(
      "Could not parse pose string '%s' (expected: 'x y z yaw_deg pitch_deg roll_deg')", s.c_str());
  }
  return {x, y, z, mrpt::DEG2RAD(yaw), mrpt::DEG2RAD(pitch), mrpt::DEG2RAD(roll)};
}

Eigen::Isometry3d poseToIsometry(const mrpt::poses::CPose3D & p)
{
  Eigen::Isometry3d iso = Eigen::Isometry3d::Identity();
  iso.linear() = p.getRotationMatrix().asEigen();
  iso.translation() = Eigen::Vector3d(p.x(), p.y(), p.z());
  return iso;
}

mrpt::poses::CPose3D isometryToPose(const Eigen::Isometry3d & iso)
{
  mrpt::math::CMatrixDouble44 m;
  for (int r = 0; r < 4; r++) {
    for (int c = 0; c < 4; c++) {
      m(r, c) = iso.matrix()(r, c);
    }
  }
  return mrpt::poses::CPose3D(m);
}
}  // namespace

CioLioOdometry::CioLioOdometry() = default;
CioLioOdometry::~CioLioOdometry() { shutdownCleanup(); }

void CioLioOdometry::onQuit() { shutdownCleanup(); }

void CioLioOdometry::shutdownCleanup()
{
  if (shutdown_cleanup_done_.exchange(true)) {
    return;
  }

  // Process the scans still queued, so that the saved trajectory has them,
  // but never block the shutdown for long:
  flushPendingScans();
  const auto waitStart = std::chrono::steady_clock::now();
  const auto maxWait = std::chrono::duration<double>(kMaxShutdownWaitSeconds);
  while (isBusy() && std::chrono::steady_clock::now() - waitStart < maxWait) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  if (isBusy()) {
    MRPT_LOG_WARN_STREAM(
      "Shutdown: " << worker_lidar_.pendingTasks() << " queued LiDAR scans discarded after waiting "
                   << kMaxShutdownWaitSeconds << " s");
  }
  worker_lidar_.clear();

  if (save_trajectory_to_file_ && !trajectory_output_file_.empty()) {
    auto lck = mrpt::lockHelper(trajectory_mtx_);
    MRPT_LOG_INFO_STREAM(
      "Saving estimated trajectory with " << trajectory_.size() << " poses to '"
                                          << trajectory_output_file_ << "' (TUM format)");
    trajectory_.saveToTextFile_TUM(trajectory_output_file_);
  }
}

void CioLioOdometry::initialize_frontend(const Yaml & cfg)
{
  MRPT_TRY_START

  std::string lidar_sensor_label = "lidar";
  std::string imu_sensor_label = "imu";
  YAML_LOAD_OPT(lidar_sensor_label, std::string);
  YAML_LOAD_OPT(imu_sensor_label, std::string);
  lidar_sensor_label_regex_ = std::regex(lidar_sensor_label);
  imu_sensor_label_regex_ = std::regex(imu_sensor_label);

  // Same key names and conventions as the DLIO, Fast-LIO2, GLIM and
  // EllipseLIO wrappers, so that the per-dataset values carry over.
  std::string imu_pose_in_lidar = "0 0 0 0 0 0";
  YAML_LOAD_OPT(imu_pose_in_lidar, std::string);
  imu_pose_in_lidar_ = parsePose6D(imu_pose_in_lidar);

  std::string baselink2lidar_pose_str = "0 0 0 0 0 0";
  YAML_LOAD_OPT(baselink2lidar_pose_str, std::string);
  baselink_pose_of_lidar_ = parsePose6D(baselink2lidar_pose_str);
  output_frame_id_ =
    baselink_pose_of_lidar_ == mrpt::poses::CPose3D::Identity() ? "lidar" : "base_link";

  YAML_LOAD_MEMBER_OPT(ignore_point_timestamps, bool);
  YAML_LOAD_MEMBER_OPT(lidar_time_offset, double);
  YAML_LOAD_MEMBER_OPT(max_imu_wait, double);
  YAML_LOAD_MEMBER_OPT(save_trajectory_to_file, bool);
  YAML_LOAD_MEMBER_OPT(trajectory_output_file, std::string);
  YAML_LOAD_MEMBER_OPT(scan_log_file, std::string);

  YAML_LOAD_OPT3(visualization_params_, show_trajectory, bool);
  YAML_LOAD_OPT3(visualization_params_, show_localmap, bool);
  YAML_LOAD_OPT3(visualization_params_, camera_follows_vehicle, bool);
  YAML_LOAD_OPT3(visualization_params_, current_pose_corner_size, float);
  YAML_LOAD_OPT3(visualization_params_, local_map_point_size, float);
  YAML_LOAD_OPT3(visualization_params_, map_update_decimation, int);

  // CIO-LIO's own parameters: same names as upstream (lio_config_fields.hpp),
  // at the top level of this YAML. Absent ones keep upstream's defaults.
  ciolio::DriverConfig dcfg;
  for (const auto & name : ciolio::Driver::parameterNames()) {
    if (cfg.has(name)) {
      dcfg.lio_params[name] = cfg[name].as<std::string>();
    }
  }
  dcfg.lidar_from_imu = poseToIsometry(imu_pose_in_lidar_);

  driver_ = std::make_unique<ciolio::Driver>(dcfg);

  if (!scan_log_file_.empty()) {
    scan_log_.open(scan_log_file_);
    ASSERTMSG_(scan_log_.is_open(), "Cannot write scan_log_file: " + scan_log_file_);
    scan_log_ << "t,ok,wall_ms,cpu_ms,imu_samples,points_in,points_filtered,map_cells,mapped,"
                 "clip_ms,index_ms,icp_ms,cov_ms,map_update_ms,icp_iterations,keypoints\n";
  }

  MRPT_LOG_INFO_STREAM(
    "CioLioOdometry initialized. lidar_sensor_label='"
    << lidar_sensor_label << "' imu_sensor_label='" << imu_sensor_label << "' imu_pose_in_lidar='"
    << imu_pose_in_lidar << "' baselink2lidar='" << baselink2lidar_pose_str
    << "' ignore_point_timestamps=" << ignore_point_timestamps_
    << " lidar_time_offset=" << lidar_time_offset_ << "\nEffective CIO-LIO parameters:\n"
    << driver_->describeConfig());

  MRPT_TRY_END
}

void CioLioOdometry::onNewObservation(const mrpt::obs::CObservation::ConstPtr & o)
{
  MRPT_TRY_START
  ASSERT_(o);

  if (std::regex_match(o->sensorLabel, imu_sensor_label_regex_)) {
    onImuObservation(o);
  } else if (std::regex_match(o->sensorLabel, lidar_sensor_label_regex_)) {
    onLidarObservation(o);
  }
  MRPT_TRY_END
}

void CioLioOdometry::onImuObservation(const mrpt::obs::CObservation::ConstPtr & o)
{
  auto imu = std::dynamic_pointer_cast<const mrpt::obs::CObservationIMU>(o);
  if (!imu || !driver_) {
    return;
  }

  // Cheap: buffered synchronously, never dropped. The worker takes from this
  // buffer the samples each scan needs.
  const auto s = toCioLioImu(*imu);
  driver_->addImu(s);
  dispatchReadyScans(s.t_ns);
}

void CioLioOdometry::onLidarObservation(const mrpt::obs::CObservation::ConstPtr & o)
{
  auto pc = std::dynamic_pointer_cast<const mrpt::obs::CObservationPointCloud>(o);
  if (!pc || !driver_) {
    return;
  }
  // Applied here, once, so that every time taken from the scan below is on
  // the corrected clock.
  if (lidar_time_offset_ != 0.0) {
    pc = withTimeOffset(*pc, lidar_time_offset_);
  }

  // Registered only once the IMU stream passes the scan's latest point, so
  // that the scan interval gets all its samples (see dispatchReadyScans()).
  {
    auto lck = mrpt::lockHelper(pending_mtx_);
    pending_scans_.emplace_back(scanEndTime(*pc, ignore_point_timestamps_), pc);
  }
  dispatchReadyScans(toNanoseconds(pc->timestamp));
}

void CioLioOdometry::dispatchReadyScans(int64_t nowNs)
{
  const int64_t lastImu = driver_->lastImuTime();
  const auto maxWaitNs = static_cast<int64_t>(max_imu_wait_ * 1e9);

  auto lck = mrpt::lockHelper(pending_mtx_);
  while (!pending_scans_.empty()) {
    const int64_t tEnd = pending_scans_.front().first;
    // As upstream's bench: a scan goes once a newer IMU sample exists.
    const bool covered = lastImu > tEnd;
    const bool imuLate = nowNs - tEnd >= maxWaitNs;
    if (!covered && !imuLate) {
      break;
    }
    dispatchScan(pending_scans_.front().first, pending_scans_.front().second);
    pending_scans_.pop_front();
  }
}

void CioLioOdometry::dispatchScan(int64_t endNs, const mrpt::obs::CObservation::ConstPtr & o)
{
  if (endNs <= last_dispatched_end_) {
    size_t n = 0;
    {
      auto lck = mrpt::lockHelper(trajectory_mtx_);
      n = ++stats_.scans_out_of_order;
    }
    MRPT_LOG_THROTTLE_WARN_FMT(
      5.0, "Dropped %zu scan(s) older than the last registered one (latest: %.3f s behind)", n,
      static_cast<double>(last_dispatched_end_ - endNs) * 1e-9);
    return;
  }
  last_dispatched_end_ = endNs;
  enqueueScan(o);
}

void CioLioOdometry::flushPendingScans()
{
  auto lck = mrpt::lockHelper(pending_mtx_);
  while (!pending_scans_.empty()) {
    dispatchScan(pending_scans_.front().first, pending_scans_.front().second);
    pending_scans_.pop_front();
  }
}

void CioLioOdometry::enqueueScan(const mrpt::obs::CObservation::ConstPtr & o)
{
  tasks_in_flight_++;
  auto fut = worker_lidar_.enqueue(&CioLioOdometry::processLidarScan, this, o);
  (void)fut;
}

void CioLioOdometry::processLidarScan(mrpt::obs::CObservation::ConstPtr o)
{
  // On the worker thread an exception would be lost in the discarded future:
  // report it, and always release the in-flight count, or isBusy() would
  // stay true forever.
  try {
    processLidarScanImpl(o);
  } catch (const std::exception & e) {
    MRPT_LOG_ERROR_STREAM("Error processing a LiDAR scan: " << e.what());
  } catch (...) {
    MRPT_LOG_ERROR("Unknown error processing a LiDAR scan");
  }
  tasks_in_flight_--;
}

void CioLioOdometry::processLidarScanImpl(const mrpt::obs::CObservation::ConstPtr & o)
{
  auto pc = std::dynamic_pointer_cast<const mrpt::obs::CObservationPointCloud>(o);
  if (!pc || !driver_) {
    return;
  }

  const auto scan = toCioLioScan(*pc, ignore_point_timestamps_);
  const auto r = driver_->processScan(scan);

  {
    auto lck = mrpt::lockHelper(trajectory_mtx_);
    if (r.ok) {
      stats_.scans_ok++;
    } else {
      stats_.scans_failed++;
    }
    stats_.wall_ms_sum += r.wall_ms;
    stats_.cpu_ms_sum += r.cpu_ms;
    stats_.wall_ms_max = std::max(stats_.wall_ms_max, r.wall_ms);
  }

  if (scan_log_.is_open()) {
    scan_log_ << std::fixed << std::setprecision(6) << static_cast<double>(r.t_ns) * 1e-9 << ','
              << (r.ok ? 1 : 0) << ',' << std::setprecision(3) << r.wall_ms << ',' << r.cpu_ms
              << ',' << r.imu_samples << ',' << scan.points.size() << ',' << r.points_filtered
              << ',' << r.map_cells << ',' << (r.mapped ? 1 : 0) << ',' << r.clip_ms << ','
              << r.index_ms << ',' << r.icp_ms << ',' << r.cov_ms << ',' << r.map_update_ms << ','
              << r.icp_iterations << ',' << r.keypoints << '\n';
  }

  if (!r.ok) {
    MRPT_LOG_WARN_STREAM(
      "Scan at t=" << std::fixed << std::setprecision(6) << static_cast<double>(r.t_ns) * 1e-9
                   << " not registered: " << r.error);
    return;
  }

  publishOutput(r);
}

void CioLioOdometry::publishOutput(const ciolio::ScanResult & r)
{
  mrpt::poses::CPose3D lastPose;
  mrpt::Clock::time_point lastStamp;

  for (const auto & p : r.poses) {
    // CIO-LIO estimates the LiDAR pose; report base_link (or the LiDAR, when
    // it is the reference frame) as the other MOLA modules do.
    const auto pose =
      worldFromBaseLink(isometryToPose(p.world_from_lidar), baselink_pose_of_lidar_);
    const auto stamp = fromNanoseconds(p.t_ns);
    {
      auto lck = mrpt::lockHelper(trajectory_mtx_);
      trajectory_.insert(stamp, pose);
    }
    lastPose = pose;
    lastStamp = stamp;
  }
  if (r.poses.empty()) {
    return;
  }

  if (anyUpdateLocalizationSubscriber()) {
    LocalizationUpdate lu;
    lu.timestamp = lastStamp;
    lu.reference_frame = "map";
    lu.child_frame = output_frame_id_;
    lu.method = "cio_lio";
    lu.pose = lastPose.asTPose();
    advertiseUpdatedLocalization(lu);
  }

  if (anyUpdateMapSubscriber() && r.mapped) {
    auto pts = mrpt::maps::CSimplePointsMap::Create();
    for (const auto & p : driver_->localMapPoints()) {
      pts->insertPointFast(p.x(), p.y(), p.z());
    }
    MapUpdate mu;
    mu.timestamp = lastStamp;
    mu.reference_frame = "map";
    mu.method = "cio_lio";
    mu.map_name = "local_map";
    mu.map = pts;
    mu.keep_last_one_only = true;
    advertiseUpdatedMap(mu);
  }

  updateVisualization(lastPose, r);
}

mrpt::poses::CPose3D CioLioOdometry::worldFromBaseLink(
  const mrpt::poses::CPose3D & worldFromLidar, const mrpt::poses::CPose3D & lidarPoseInBaseLink)
{
  mrpt::poses::CPose3D baseLinkPoseInLidar = lidarPoseInBaseLink;
  baseLinkPoseInLidar.inverse();
  return worldFromLidar + baseLinkPoseInLidar;
}

void CioLioOdometry::updateVisualization(
  const mrpt::poses::CPose3D & pose, const ciolio::ScanResult & r)
{
  if (!visualizer_) {
    return;
  }

  if (visualization_params_.current_pose_corner_size > 0) {
    auto glVehicle = mrpt::viz::CSetOfObjects::Create();
    glVehicle->insert(
      mrpt::viz::stock_objects::CornerXYZ(visualization_params_.current_pose_corner_size));
    glVehicle->setPose(pose);
    visualizer_->update_3d_object("ciolio/vehicle", glVehicle);
  }

  updateVisualizationPath(pose);
  updateVisualizationLocalMap();

  if (visualization_params_.camera_follows_vehicle) {
    const mrpt::math::TPoint3Df lookAt(pose.x(), pose.y(), pose.z());
    visualizer_->update_viewport_look_at(lookAt);
  }

  if (!gui_created_) {
    internalBuildGUI();
    gui_created_ = true;
  }
  if (gui_.lbStatus) {
    gui_.lbStatus->set(mrpt::format(
      "t=%.03f | map cells: %zu | busy: %s\nscan: %.1f ms, %zu points, %zu IMU samples",
      static_cast<double>(r.t_ns) * 1e-9, r.map_cells, isBusy() ? "yes" : "no", r.wall_ms,
      r.points_filtered, r.imu_samples));
  }
}

void CioLioOdometry::updateVisualizationPath(const mrpt::poses::CPose3D & pose)
{
  if (!visualization_params_.show_trajectory) {
    visualizer_->update_3d_object("ciolio/path", mrpt::viz::CSetOfObjects::Create());
    return;
  }

  if (!gl_estimated_path_) {
    gl_estimated_path_ = mrpt::viz::CSetOfLines::Create();
    gl_estimated_path_->setColor_u8(0x20, 0x20, 0xe0, 0xff);
  }

  const auto t = pose.translation();
  if (gl_estimated_path_->empty()) {
    gl_estimated_path_->appendLine(t, t);
  } else {
    gl_estimated_path_->appendLineStrip(t);
  }

  // A fresh copy for the GUI thread, so this buffer can keep growing.
  auto pathGrp = mrpt::viz::CSetOfObjects::Create();
  pathGrp->insert(mrpt::viz::CSetOfLines::Create(*gl_estimated_path_));
  visualizer_->update_3d_object("ciolio/path", pathGrp);
}

void CioLioOdometry::updateVisualizationLocalMap()
{
  if (!visualization_params_.show_localmap) {
    visualizer_->update_3d_object("ciolio/localmap", mrpt::viz::CSetOfObjects::Create());
    return;
  }

  if (++map_viz_update_counter_ < visualization_params_.map_update_decimation) {
    return;
  }
  map_viz_update_counter_ = 0;

  const auto mapPts = driver_->localMapPoints();
  if (mapPts.empty()) {
    return;
  }

  auto pointsMap = mrpt::maps::CSimplePointsMap::Create();
  pointsMap->reserve(mapPts.size());
  for (const auto & p : mapPts) {
    pointsMap->insertPointFast(p.x(), p.y(), p.z());
  }

  auto glCloud = mrpt::viz::CPointCloudColoured::Create();
  glCloud->loadFromPointsMap(pointsMap.get());
  glCloud->setPointSize(visualization_params_.local_map_point_size);

  const auto bbox = pointsMap->boundingBox();
  glCloud->recolorizeByCoordinate(bbox.min.z, bbox.max.z, 2 /*Z*/, mrpt::img::TColormap::cmJET);

  auto grp = mrpt::viz::CSetOfObjects::Create();
  grp->insert(glCloud);
  visualizer_->update_3d_object("ciolio/localmap", grp);
}

void CioLioOdometry::internalBuildGUI()
{
  using namespace mola::gui;

  gui_.lbStatus = std::make_shared<LiveString>(" ");

  Tab tab;
  tab.title = "Status";
  tab.widgets.emplace_back(Label{gui_.lbStatus});
  tab.widgets.emplace_back(CheckBox{
    "Show trajectory", visualization_params_.show_trajectory,
    [this](bool checked) { visualization_params_.show_trajectory = checked; }});
  tab.widgets.emplace_back(CheckBox{
    "Show local map", visualization_params_.show_localmap,
    [this](bool checked) { visualization_params_.show_localmap = checked; }});
  tab.widgets.emplace_back(CheckBox{
    "Camera follows vehicle", visualization_params_.camera_follows_vehicle,
    [this](bool checked) { visualization_params_.camera_follows_vehicle = checked; }});

  WindowDescription desc;
  desc.title = "CIO-LIO";
  desc.position = {5, 700};
  desc.size = {320, 0};
  desc.tabs.emplace_back(std::move(tab));

  visualizer_->create_subwindow_from_description(desc);
}

void CioLioOdometry::spinOnce() {}

bool CioLioOdometry::isBusy() const
{
  return tasks_in_flight_.load() > 0 || worker_lidar_.pendingTasks() > 0;
}

mrpt::poses::CPose3DInterpolator CioLioOdometry::estimatedTrajectory() const
{
  auto lck = mrpt::lockHelper(trajectory_mtx_);
  return trajectory_;
}

CioLioOdometry::RunStats CioLioOdometry::runStats() const
{
  auto lck = mrpt::lockHelper(trajectory_mtx_);
  return stats_;
}

}  // namespace mola
