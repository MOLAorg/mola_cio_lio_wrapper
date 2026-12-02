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
 * @file   test_driver.cpp
 * @brief  ciolio::Driver on a synthetic, static room scanned at 10 Hz.
 */
#include <ciolio/Driver.h>
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <vector>

namespace
{
constexpr int64_t kScanPeriodNs = 100'000'000;  // 10 Hz
constexpr int64_t kImuPeriodNs = 5'000'000;     // 200 Hz

/// A closed box room seen from inside, points on its six faces, with the
/// time of each point spread over the sweep that ends at tEnd.
ciolio::Scan makeRoomScan(int64_t tEnd)
{
  ciolio::Scan scan;
  const double hx = 6.0;
  const double hy = 4.0;
  const double hz = 2.5;
  const double step = 0.1;
  auto add = [&](double x, double y, double z) {
    scan.points.emplace_back(x, y, z);
    const double azimuth01 = (std::atan2(y, x) + M_PI) / (2 * M_PI);
    scan.t_ns.push_back(tEnd - kScanPeriodNs + static_cast<int64_t>(azimuth01 * kScanPeriodNs));
  };
  for (double a = -hx; a <= hx; a += step) {
    for (double b = -hy; b <= hy; b += step) {
      add(a, b, -hz);
      add(a, b, hz);
    }
    for (double c = -hz; c <= hz; c += step) {
      add(a, -hy, c);
      add(a, hy, c);
    }
  }
  for (double b = -hy; b <= hy; b += step) {
    for (double c = -hz; c <= hz; c += step) {
      add(-hx, b, c);
      add(hx, b, c);
    }
  }
  return scan;
}

ciolio::ImuSample stationaryImu(int64_t t)
{
  ciolio::ImuSample s;
  s.t_ns = t;
  s.acc = Eigen::Vector3d(0, 0, 9.81);
  return s;
}

}  // namespace

TEST(CioLioDriver, StaticRoomStaysPut)
{
  ciolio::DriverConfig cfg;
  cfg.lio_params["max_range"] = "50.0";
  ciolio::Driver driver(cfg);

  // A sequence-relative clock that starts at 0, as KITTI's.
  int64_t tImu = 0;
  size_t posesTotal = 0;
  for (int k = 0; k < 20; k++) {
    const int64_t tScanEnd = k * kScanPeriodNs;
    // IMU up to, and one sample past, the end of the scan:
    while (driver.lastImuTime() <= tScanEnd) {
      driver.addImu(stationaryImu(tImu));
      tImu += kImuPeriodNs;
    }

    const auto r = driver.processScan(makeRoomScan(tScanEnd));
    ASSERT_TRUE(r.ok) << "scan " << k << ": " << r.error;
    EXPECT_EQ(r.t_ns, tScanEnd);
    if (k > 0) {
      // Exactly the samples in [previous scan end, this scan end):
      EXPECT_EQ(r.imu_samples, static_cast<size_t>(kScanPeriodNs / kImuPeriodNs)) << "scan " << k;
    }
    for (const auto & p : r.poses) {
      EXPECT_LT(p.world_from_lidar.translation().norm(), 0.02) << "scan " << k;
      EXPECT_LE(p.t_ns, tScanEnd);
    }
    posesTotal += r.poses.size();
  }
  // With the initialization phase, the first scan's pose comes with the second.
  EXPECT_EQ(posesTotal, 20u);
}

TEST(CioLioDriver, UnknownParameterThrows)
{
  ciolio::DriverConfig cfg;
  cfg.lio_params["no_such_parameter"] = "1";
  EXPECT_THROW(ciolio::Driver{cfg}, std::invalid_argument);
}
