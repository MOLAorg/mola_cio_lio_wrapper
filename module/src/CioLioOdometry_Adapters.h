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
 * @file   CioLioOdometry_Adapters.h
 * @brief  Conversions between MRPT/MOLA and ciolio::Driver plain types
 *         (private to this module, not installed).
 */
#pragma once

#include <ciolio/Driver.h>
#include <mrpt/core/Clock.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/obs/CObservationPointCloud.h>

#include <cstdint>

namespace mola
{
/** Exact conversion of an MRPT timestamp to UNIX time in nanoseconds. */
int64_t toNanoseconds(const mrpt::Clock::time_point & t);

/** Inverse of toNanoseconds(), to 100 ns (MRPT's clock resolution). */
mrpt::Clock::time_point fromNanoseconds(int64_t ns);

/** Latest point time of a scan [ns]: the observation time plus the largest
 * per-point time offset among its valid returns (finite and not the all-zero
 * placeholder of a missing return), or the observation time if there are no
 * per-point times or they are ignored. */
int64_t scanEndTime(const mrpt::obs::CObservationPointCloud & obs, bool ignorePointTimestamps);

/** Points (non-finite ones dropped) and their absolute times. Per-point
 * times in MOLA clouds are offsets from the observation time, whatever the
 * sensor convention; without them, or when ignored, every point takes the
 * observation time (as upstream does with `deskew: false`). The time of a
 * point that is not a valid return is clamped into the span of those that
 * are, since it may come from outside the sweep. */
ciolio::Scan toCioLioScan(
  const mrpt::obs::CObservationPointCloud & obs, bool ignorePointTimestamps);

ciolio::ImuSample toCioLioImu(const mrpt::obs::CObservationIMU & obs);

/** A copy of a LiDAR observation with its timestamp moved by `offsetSec`
 * (to MRPT's clock resolution, 100 ns), for a LiDAR whose stamps are
 * consistently late or early against the IMU. The per-point times are offsets
 * from the observation time, so they all move with it. The point cloud is
 * shared, not copied. */
mrpt::obs::CObservationPointCloud::Ptr withTimeOffset(
  const mrpt::obs::CObservationPointCloud & obs, double offsetSec);

}  // namespace mola
