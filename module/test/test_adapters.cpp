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
 * @file   test_adapters.cpp
 * @brief  Time span of a converted scan.
 *
 * It must be that of the valid returns: the scan is held until the IMU
 * covers its end.
 */

#include <gtest/gtest.h>
#include <mrpt/maps/CGenericPointsMap.h>

#include <algorithm>

#include "CioLioOdometry_Adapters.h"

using mola::scanEndTime;
using mola::toCioLioScan;
using mola::toNanoseconds;
using mola::withTimeOffset;

namespace
{
constexpr double kObsTime = 1000.0;  // [s]
constexpr float kSweep = 0.09375f;   // [s], exact in binary
constexpr float kStaleTime = 3.5f;   // [s], far outside the sweep

// Four returns at 5 m spread over one sweep, then two missing returns (all
// zeros) with `strayTime`.
mrpt::obs::CObservationPointCloud makeScan(float strayTime)
{
  auto pc = mrpt::maps::CGenericPointsMap::Create();
  pc->registerField_float(mrpt::maps::CPointsMap::POINT_FIELD_TIMESTAMP);
  auto add = [&](float x, float y, float z, float t) {
    pc->insertPointFast(x, y, z);
    pc->insertPointField_float(mrpt::maps::CPointsMap::POINT_FIELD_TIMESTAMP, t);
  };
  add(5.0f, 0.0f, 0.0f, 0.0f);
  add(0.0f, 5.0f, 0.0f, 0.03125f);
  add(-5.0f, 0.0f, 0.0f, 0.0625f);
  add(0.0f, -5.0f, 0.0f, kSweep);
  add(0.0f, 0.0f, 0.0f, strayTime);
  add(0.0f, 0.0f, 0.0f, strayTime);

  mrpt::obs::CObservationPointCloud obs;
  obs.timestamp = mrpt::Clock::fromDouble(kObsTime);
  obs.pointcloud = pc;
  return obs;
}

constexpr int64_t kSweepNs = 93'750'000;

}  // namespace

TEST(CioLioAdapters, TimeSpanIsThatOfTheValidReturns)
{
  for (const float strayTime : {kStaleTime, -kStaleTime}) {
    const auto obs = makeScan(strayTime);
    const int64_t t0 = toNanoseconds(obs.timestamp);
    const auto scan = toCioLioScan(obs, false);

    // The missing returns pass, with their time clamped into the span.
    ASSERT_EQ(scan.points.size(), 6u);
    ASSERT_EQ(scan.t_ns.size(), 6u);
    EXPECT_EQ(*std::min_element(scan.t_ns.begin(), scan.t_ns.end()), t0);
    EXPECT_EQ(*std::max_element(scan.t_ns.begin(), scan.t_ns.end()), t0 + kSweepNs);
    EXPECT_EQ(scanEndTime(obs, false), t0 + kSweepNs);
  }
}

TEST(CioLioAdapters, ScanWithoutValidReturnsEndsAtTheObservationTime)
{
  auto pc = mrpt::maps::CGenericPointsMap::Create();
  pc->registerField_float(mrpt::maps::CPointsMap::POINT_FIELD_TIMESTAMP);
  pc->insertPointFast(0.0f, 0.0f, 0.0f);
  pc->insertPointField_float(mrpt::maps::CPointsMap::POINT_FIELD_TIMESTAMP, kStaleTime);
  mrpt::obs::CObservationPointCloud obs;
  obs.timestamp = mrpt::Clock::fromDouble(kObsTime);
  obs.pointcloud = pc;

  const auto scan = toCioLioScan(obs, false);
  ASSERT_EQ(scan.t_ns.size(), 1u);
  EXPECT_EQ(scan.t_ns.front(), toNanoseconds(obs.timestamp));
  EXPECT_EQ(scanEndTime(obs, false), toNanoseconds(obs.timestamp));
}

TEST(CioLioAdapters, TimeOffsetMovesTheScanAndKeepsTheOriginal)
{
  const auto obs = makeScan(kStaleTime);
  const int64_t t0 = toNanoseconds(obs.timestamp);
  const auto shifted = withTimeOffset(obs, -0.1);

  constexpr int64_t kOffsetNs = -100'000'000;
  EXPECT_EQ(toNanoseconds(shifted->timestamp), t0 + kOffsetNs);
  EXPECT_EQ(scanEndTime(*shifted, false), t0 + kOffsetNs + kSweepNs);
  EXPECT_EQ(toCioLioScan(*shifted, false).t_ns.front(), t0 + kOffsetNs);
  EXPECT_EQ(shifted->pointcloud, obs.pointcloud);
  EXPECT_EQ(toNanoseconds(obs.timestamp), t0);
}

TEST(CioLioAdapters, IgnoredPointTimesGiveTheObservationTime)
{
  const auto obs = makeScan(kStaleTime);
  const int64_t t0 = toNanoseconds(obs.timestamp);
  const auto scan = toCioLioScan(obs, true);

  ASSERT_EQ(scan.t_ns.size(), 6u);
  EXPECT_EQ(scan.t_ns.front(), t0);
  EXPECT_EQ(scan.t_ns.back(), t0);
  EXPECT_EQ(scanEndTime(obs, true), t0);
}
