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
#include <cmath>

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
  return obsTime + secondsToNs(static_cast<double>(*std::max_element(ts->begin(), ts->end())));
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

  out.points.reserve(n);
  out.t_ns.reserve(n);
  for (size_t i = 0; i < n; i++) {
    if (!std::isfinite(xs[i]) || !std::isfinite(ys[i]) || !std::isfinite(zs[i])) {
      continue;
    }
    out.points.emplace_back(xs[i], ys[i], zs[i]);
    out.t_ns.push_back(ts ? obsTime + secondsToNs(static_cast<double>((*ts)[i])) : obsTime);
  }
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
