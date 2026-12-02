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
 * @file   register.cpp
 * @brief  Register MOLA modules in the factory
 */

/** \defgroup mola_cio_lio_wrapper_grp mola_cio_lio_wrapper
 * MOLA module: CIO-LIO LiDAR-inertial odometry wrapper.
 */

#include <mola_cio_lio_wrapper/CioLioOdometry.h>
#include <mrpt/core/initializer.h>
#include <mrpt/rtti/CObject.h>

MRPT_INITIALIZER(do_register_mola_cio_lio_wrapper)  // NOLINT
{
  using mrpt::rtti::registerClass;

  MOLA_REGISTER_MODULE(mola::CioLioOdometry);
}
