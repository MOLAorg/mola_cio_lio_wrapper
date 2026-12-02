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
 * @file   Driver.cpp
 * @brief  ROS-free, MOLA-free front end of the vendored CIO-LIO odometry.
 */
#include <ciolio/Driver.h>
#include <time.h>

#include <algorithm>
#include <chrono>
#include <cio_lio_core/lio.hpp>
#include <cio_lio_core/lio_config_fields.hpp>
#include <deque>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <type_traits>

namespace ciolio
{
namespace
{
using cio_lio::core::LIO;

double processCpuMs()
{
  timespec now{};
  clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &now);
  return static_cast<double>(now.tv_sec) * 1e3 + static_cast<double>(now.tv_nsec) * 1e-6;
}

bool parseBool(const std::string & name, const std::string & value)
{
  if (value == "true" || value == "True" || value == "1") {
    return true;
  }
  if (value == "false" || value == "False" || value == "0") {
    return false;
  }
  throw std::invalid_argument("CIO-LIO parameter '" + name + "': not a bool: '" + value + "'");
}

/// Same parsing as upstream's cio_lio_bench, one setter per LIOConfig field.
void applyParam(LIO::Config & config, const std::string & name, const std::string & value)
{
  bool found = false;
  cio_lio::core::visitConfigFields([&](const auto & field) {
    if (found || name != field.name) {
      return;
    }
    found = true;
    using Value = std::remove_cv_t<std::remove_reference_t<decltype(config.*field.member)>>;
    if constexpr (std::is_same_v<Value, bool>) {
      config.*field.member = parseBool(name, value);
    } else if constexpr (std::is_same_v<Value, int>) {
      config.*field.member = std::stoi(value);
    } else {
      config.*field.member = std::stod(value);
    }
  });
  if (!found) {
    throw std::invalid_argument(
      "Unknown CIO-LIO parameter '" + name + "' (see cio_lio_core/lio_config_fields.hpp)");
  }
}

// Upstream reads a zero time as "no scan received yet", which a dataset with
// a sequence-relative clock (starting at 0) would hit. Every time crosses
// into the odometry shifted by this bias; only differences matter to it.
constexpr int64_t kTimeBiasNs = INT64_C(1000000000);

Sophus::SE3d toSophus(const Eigen::Isometry3d & T)
{
  Eigen::Matrix3d R = T.rotation();
  return Sophus::SE3d(Eigen::Quaterniond(R).normalized(), T.translation());
}

}  // namespace

int64_t Scan::endTime() const
{
  if (t_ns.empty()) {
    return 0;
  }
  return *std::max_element(t_ns.begin(), t_ns.end());
}

struct Driver::Impl
{
  explicit Impl(const LIO::Config & c, const Sophus::SE3d & imuToBase)
  : lio(c), imu_to_base(imuToBase)
  {
  }

  LIO lio;
  Sophus::SE3d imu_to_base;

  mutable std::mutex imu_mtx;
  std::deque<cio_lio::map::ImuControl> imu_buffer;
  int64_t last_imu_time = std::numeric_limits<int64_t>::min();

  /// Entries of lio.poses_with_timestamps already returned.
  size_t poses_reported = 0;
};

Driver::Driver(const DriverConfig & cfg)
{
  LIO::Config config;
  for (const auto & [name, value] : cfg.lio_params) {
    applyParam(config, name, value);
  }
  // LIO's constructor validates the ranges.
  impl_ = std::make_unique<Impl>(config, toSophus(cfg.lidar_from_imu));
}

Driver::~Driver() = default;

std::vector<std::string> Driver::parameterNames()
{
  std::vector<std::string> names;
  cio_lio::core::visitConfigFields(
    [&](const auto & field) { names.emplace_back(std::string(field.name)); });
  return names;
}

std::string Driver::describeConfig() const
{
  std::ostringstream os;
  const auto & config = impl_->lio.config;
  cio_lio::core::visitConfigFields(
    [&](const auto & field) { os << field.name << ": " << config.*field.member << "\n"; });
  return os.str();
}

void Driver::addImu(const ImuSample & s)
{
  cio_lio::map::ImuControl imu;
  imu.time = cio_lio::map::Nsec(s.t_ns + kTimeBiasNs);
  imu.acceleration = s.acc;
  imu.angular_velocity = s.gyro;

  std::lock_guard<std::mutex> lck(impl_->imu_mtx);
  impl_->imu_buffer.push_back(imu);
  impl_->last_imu_time = std::max(impl_->last_imu_time, s.t_ns);
}

int64_t Driver::lastImuTime() const
{
  std::lock_guard<std::mutex> lck(impl_->imu_mtx);
  return impl_->last_imu_time;
}

ScanResult Driver::processScan(const Scan & scan)
{
  ScanResult r;
  r.t_ns = scan.endTime();

  if (scan.points.empty() || scan.points.size() != scan.t_ns.size()) {
    r.error = "empty scan, or point and time counts differ";
    return r;
  }

  // As upstream's bench: the samples strictly older than the scan's latest
  // point belong to this interval, the rest wait for the next scan.
  std::vector<cio_lio::map::ImuControl> imus;
  {
    std::lock_guard<std::mutex> lck(impl_->imu_mtx);
    const auto end = cio_lio::map::Nsec(r.t_ns + kTimeBiasNs);
    while (!impl_->imu_buffer.empty() && impl_->imu_buffer.front().time < end) {
      imus.push_back(impl_->imu_buffer.front());
      impl_->imu_buffer.pop_front();
    }
  }
  r.imu_samples = imus.size();

  auto & lio = impl_->lio;

  const auto t0 = std::chrono::steady_clock::now();
  const double cpu0 = processCpuMs();
  try {
    for (const auto & imu : imus) {
      lio.add_imu_measurement(impl_->imu_to_base, imu);
    }

    cio_lio::map::TimestampVector times;
    times.reserve(scan.t_ns.size());
    for (const int64_t t : scan.t_ns) {
      times.emplace_back(t + kTimeBiasNs);
    }

    const auto filtered = lio.register_scan(scan.points, times);
    r.points_filtered = filtered.size();
    r.ok = true;
  } catch (const std::exception & e) {
    r.error = e.what();
  }
  r.wall_ms =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  r.cpu_ms = processCpuMs() - cpu0;

  const auto & record = lio.poses_with_timestamps;
  for (size_t i = impl_->poses_reported; i < record.size(); i++) {
    StampedPose p;
    p.t_ns = record[i].first.count() - kTimeBiasNs;
    p.world_from_lidar.linear() = record[i].second.so3().matrix();
    p.world_from_lidar.translation() = record[i].second.translation();
    r.poses.push_back(p);
  }
  impl_->poses_reported = record.size();

#ifdef CIO_LIO_ENABLE_DEBUG_TOPICS
  if (r.ok && lio.last_debug_info) {
    const auto & d = *lio.last_debug_info;
    r.clip_ms = d.clip_time_ms;
    r.index_ms = d.decoupled_preprocess_time_ms;
    r.icp_ms = d.icp_time_ms;
    r.map_update_ms = d.map_update_time_ms;
    r.icp_iterations = d.icp_iterations;
    r.keypoints = static_cast<size_t>(d.keypoints_count);
    r.cov_ms = lio.last_pose_cov.time_ms;
  }
  lio.last_debug_info.reset();
#endif

  r.mapped = lio.last_scan_mapped;
  r.map_cells = lio.map.cellCount();
  return r;
}

std::vector<Eigen::Vector3f> Driver::localMapPoints() const
{
  std::vector<Eigen::Vector3d> pts;
  impl_->lio.map.pointcloud(pts);
  std::vector<Eigen::Vector3f> out;
  out.reserve(pts.size());
  for (const auto & p : pts) {
    out.emplace_back(p.cast<float>());
  }
  return out;
}

}  // namespace ciolio
