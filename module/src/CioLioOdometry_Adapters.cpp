/*               _
 _ __ ___   ___ | | __ _
| '_ ` _ \ / _ \| |/ _` | Modular Optimization framework for
| | | | | | (_) | | (_| | Localization and mApping (MOLA)
|_| |_| |_|\___/|_|\__,_| https://github.com/MOLAorg/mola

 Copyright (C) 2026, Jose Luis Blanco-Claraco
 SPDX-License-Identifier: GPL-3.0
 See LICENSE for full license information.
*/

/**
 * @file   CioLioOdometry_Adapters.cpp
 * @brief  Conversions between MRPT/MOLA and ciolio::Driver plain types
 */
#include "CioLioOdometry_Adapters.h"

#include <mrpt/maps/CPointsMap.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>

namespace mola
{
namespace
{
/// MRPT clock ticks (100 ns) between 1601-01-01 and the UNIX epoch.
constexpr int64_t kUnixEpochOffsetTicks = INT64_C(116444736) * INT64_C(1000000000);

/// Per-point time offsets [s], or nullptr if the cloud has none usable.
const mrpt::aligned_std_vector<float> * pointTimes(
  const mrpt::obs::CObservationPointCloud & obs, bool ignorePointTimestamps)
{
  if (!obs.pointcloud || ignorePointTimestamps) {
    return nullptr;
  }
  const auto * ts =
    obs.pointcloud->getPointsBufferRef_float_field(mrpt::maps::CPointsMap::POINT_FIELD_TIMESTAMP);
  if (!ts || ts->empty() || ts->size() != obs.pointcloud->size()) {
    return nullptr;
  }
  return ts;
}

int64_t secondsToNs(double s) { return static_cast<int64_t>(std::llround(s * 1e9)); }

/// True for an actual return: finite coordinates, and not the all-zero
/// placeholder that LiDAR drivers write for a missing return.
bool isValidReturn(float x, float y, float z)
{
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
    return false;
  }
  return x != 0.0f || y != 0.0f || z != 0.0f;
}

/// Smallest and largest per-point time offset [s] among the valid returns of
/// a cloud. Any other point (a missing return, typically) may carry a time
/// from outside the sweep, so it does not count.
struct TimeSpan
{
  bool any = false;
  float tMin = 0.0f;
  float tMax = 0.0f;
};

TimeSpan validTimeSpan(
  const mrpt::maps::CPointsMap & pts, const mrpt::aligned_std_vector<float> & ts)
{
  const auto & xs = pts.getPointsBufferRef_x();
  const auto & ys = pts.getPointsBufferRef_y();
  const auto & zs = pts.getPointsBufferRef_z();
  TimeSpan span;
  for (size_t i = 0; i < ts.size(); i++) {
    if (!isValidReturn(xs[i], ys[i], zs[i])) {
      continue;
    }
    span.tMin = span.any ? std::min(span.tMin, ts[i]) : ts[i];
    span.tMax = span.any ? std::max(span.tMax, ts[i]) : ts[i];
    span.any = true;
  }
  return span;
}

}  // namespace

int64_t toNanoseconds(const mrpt::Clock::time_point & t)
{
  return (t.time_since_epoch().count() - kUnixEpochOffsetTicks) * 100;
}

mrpt::Clock::time_point fromNanoseconds(int64_t ns)
{
  return mrpt::Clock::time_point(mrpt::Clock::duration(ns / 100 + kUnixEpochOffsetTicks));
}

int64_t scanEndTime(const mrpt::obs::CObservationPointCloud & obs, bool ignorePointTimestamps)
{
  const int64_t obsTime = toNanoseconds(obs.timestamp);
  const auto * ts = pointTimes(obs, ignorePointTimestamps);
  if (!ts) {
    return obsTime;
  }
  const TimeSpan span = validTimeSpan(*obs.pointcloud, *ts);
  return obsTime + secondsToNs(static_cast<double>(span.tMax));
}

ciolio::Scan toCioLioScan(const mrpt::obs::CObservationPointCloud & obs, bool ignorePointTimestamps)
{
  ciolio::Scan out;
  if (!obs.pointcloud) {
    return out;
  }

  const auto & xs = obs.pointcloud->getPointsBufferRef_x();
  const auto & ys = obs.pointcloud->getPointsBufferRef_y();
  const auto & zs = obs.pointcloud->getPointsBufferRef_z();
  const size_t n = xs.size();
  const auto * ts = pointTimes(obs, ignorePointTimestamps);
  const int64_t obsTime = toNanoseconds(obs.timestamp);
  const TimeSpan span = ts ? validTimeSpan(*obs.pointcloud, *ts) : TimeSpan();

  out.points.reserve(n);
  out.t_ns.reserve(n);
  for (size_t i = 0; i < n; i++) {
    if (!std::isfinite(xs[i]) || !std::isfinite(ys[i]) || !std::isfinite(zs[i])) {
      continue;
    }
    out.points.emplace_back(xs[i], ys[i], zs[i]);
    // Clamped into the span of the valid returns: a no-op for those, and it
    // keeps a missing return from stretching the scan in time.
    out.t_ns.push_back(
      ts ? obsTime + secondsToNs(static_cast<double>(std::clamp((*ts)[i], span.tMin, span.tMax)))
         : obsTime);
  }
  return out;
}

mrpt::obs::CObservationPointCloud::Ptr withTimeOffset(
  const mrpt::obs::CObservationPointCloud & obs, double offsetSec)
{
  auto out = std::make_shared<mrpt::obs::CObservationPointCloud>(obs);
  out->timestamp +=
    std::chrono::duration_cast<mrpt::Clock::duration>(std::chrono::duration<double>(offsetSec));
  return out;
}

ciolio::ImuSample toCioLioImu(const mrpt::obs::CObservationIMU & obs)
{
  ciolio::ImuSample s;
  s.t_ns = toNanoseconds(obs.timestamp);
  s.acc = Eigen::Vector3d(
    obs.get(mrpt::obs::IMU_X_ACC), obs.get(mrpt::obs::IMU_Y_ACC), obs.get(mrpt::obs::IMU_Z_ACC));
  s.gyro = Eigen::Vector3d(
    obs.get(mrpt::obs::IMU_WX), obs.get(mrpt::obs::IMU_WY), obs.get(mrpt::obs::IMU_WZ));
  return s;
}

}  // namespace mola
