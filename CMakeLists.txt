# ------------------------------------------------------------------------------
#                       mola_cio_lio_wrapper
#
# Copyright (C) 2026, Jose Luis Blanco-Claraco
# All rights reserved.
# Released under GNU GPL v3. See LICENSE file.
# See THIRD_PARTY_NOTICES.md for the licensing terms of the vendored
# CIO-LIO / Bonxai / Sophus code under third_party/.
# ------------------------------------------------------------------------------

cmake_minimum_required(VERSION 3.22...3.31)  # Ubuntu 22.04+

if("$ENV{ROS_VERSION}" STREQUAL "2")
  set(DETECTED_ROS2 TRUE)
endif()

project(mola_cio_lio_wrapper LANGUAGES CXX)

# MOLA CMake scripts: "mola_xxx()"
find_package(mola_common REQUIRED)

find_package(Eigen3 REQUIRED)
find_package(TBB REQUIRED CONFIG)
find_package(mrpt_maps REQUIRED)
find_package(mrpt_obs REQUIRED)
find_package(CLI11 REQUIRED)
find_package(mola_kernel REQUIRED)
find_package(mola_yaml REQUIRED)

if(DETECTED_ROS2)
  find_package(ament_cmake REQUIRED)
  if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
  endif()
endif()

# -----------------------------------------------------------------------------
#  cio_lio_core_vendored: upstream's ROS-free libraries (cio_lio_map,
#  cio_lio_core, unmodified) plus ciolio::Driver, which feeds them as
#  upstream's offline bench does. No ROS or MOLA dependency.
#
#  Upstream needs C++20; ciolio/Driver.h is plain C++17 so that this
#  requirement stays private to this static library.
# -----------------------------------------------------------------------------
set(CIOLIO_UPSTREAM_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party/cio_lio)
set(CIOLIO_UPSTREAM_SOURCES
  ${CIOLIO_UPSTREAM_DIR}/cio_lio_map/src/bonxai_local_map.cpp
  ${CIOLIO_UPSTREAM_DIR}/cio_lio_map/src/covariance_informed_cell.cpp
  ${CIOLIO_UPSTREAM_DIR}/cio_lio_map/src/decoupled_voxel_index.cpp
  ${CIOLIO_UPSTREAM_DIR}/cio_lio_map/src/voxel_down_sample.cpp
  ${CIOLIO_UPSTREAM_DIR}/cio_lio_map/src/voxel_gaussian.cpp
  ${CIOLIO_UPSTREAM_DIR}/cio_lio_map/src/voxel_grouping.cpp
  ${CIOLIO_UPSTREAM_DIR}/cio_lio_core/src/cloud_deskewing.cpp
  ${CIOLIO_UPSTREAM_DIR}/cio_lio_core/src/imu_preintegration.cpp
  ${CIOLIO_UPSTREAM_DIR}/cio_lio_core/src/lio.cpp
  ${CIOLIO_UPSTREAM_DIR}/cio_lio_core/src/pose_covariance.cpp
  ${CIOLIO_UPSTREAM_DIR}/cio_lio_core/src/preprocess_scan.cpp
  ${CIOLIO_UPSTREAM_DIR}/cio_lio_core/src/process_timestamps.cpp
  ${CIOLIO_UPSTREAM_DIR}/cio_lio_core/src/voxel_map_stats.cpp
)
# Vendored code is built as upstream wrote it: its warnings are not ours.
set_source_files_properties(${CIOLIO_UPSTREAM_SOURCES} PROPERTIES COMPILE_OPTIONS "-w")

add_library(cio_lio_core_vendored STATIC
  ${CIOLIO_UPSTREAM_SOURCES}
  core/src/Driver.cpp
)
target_include_directories(cio_lio_core_vendored
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/core/include>
)
target_include_directories(cio_lio_core_vendored SYSTEM
  PRIVATE
    ${CIOLIO_UPSTREAM_DIR}/cio_lio_core/include
    ${CIOLIO_UPSTREAM_DIR}/cio_lio_map/include
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/bonxai_core/include
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/Sophus
)
# Upstream's per-stage diagnostics (what its benchmark builds enable): timing
# and counters only, the estimate is unchanged. Exposed in ciolio::ScanResult.
option(CIOLIO_STAGE_TIMING "Per-stage timing and counters from upstream" ON)
if(CIOLIO_STAGE_TIMING)
  target_compile_definitions(cio_lio_core_vendored PRIVATE CIO_LIO_ENABLE_DEBUG_TOPICS=1)
endif()
# Upstream builds Sophus without fmt (its FetchContent sets this option).
target_compile_definitions(cio_lio_core_vendored PRIVATE SOPHUS_USE_BASIC_LOGGING)
target_compile_features(cio_lio_core_vendored PRIVATE cxx_std_20)
target_link_libraries(cio_lio_core_vendored
  PUBLIC Eigen3::Eigen
  PRIVATE TBB::tbb
)
set_target_properties(cio_lio_core_vendored PROPERTIES POSITION_INDEPENDENT_CODE ON)

# -----------------------------------------------------------------------------
#  mola_cio_lio_wrapper: the mola-cli module
# -----------------------------------------------------------------------------
mola_add_library(
  TARGET ${PROJECT_NAME}
  SOURCES
    module/src/CioLioOdometry.cpp
    module/src/CioLioOdometry_Adapters.cpp
    # Last:
    module/src/register.cpp
  PUBLIC_LINK_LIBRARIES
    mrpt::mrpt_maps
    mrpt::mrpt_obs
    mola::mola_kernel
    mola::mola_yaml
  PRIVATE_LINK_LIBRARIES
    # Static and not exported: absorbed into this .so.
    cio_lio_core_vendored
  CMAKE_DEPENDENCIES
    mola_kernel
    mrpt_maps
)

target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/module/include>
    $<INSTALL_INTERFACE:include>
  PRIVATE
    module/src
)
install(
  DIRECTORY module/include/
  DESTINATION ${CMAKE_INSTALL_PREFIX}/include
)

install(
  DIRECTORY
    mola-cli-launchs
    pipelines
  DESTINATION
    share/${PROJECT_NAME}
)

# -----------------------------------------------------------------------------
#  Tests: the driver's scan/IMU bookkeeping, on synthetic data, and the time
#  span of a converted scan.
# -----------------------------------------------------------------------------
if(DETECTED_ROS2 AND BUILD_TESTING AND ament_cmake_gtest_FOUND)
  ament_add_gtest(test_ciolio_driver core/test/test_driver.cpp)
  target_link_libraries(test_ciolio_driver cio_lio_core_vendored)

  # The adapters are private to the module: their header is in its sources.
  ament_add_gtest(test_ciolio_adapters module/test/test_adapters.cpp)
  target_include_directories(test_ciolio_adapters PRIVATE module/src)
  target_link_libraries(test_ciolio_adapters ${PROJECT_NAME} cio_lio_core_vendored)
endif()

# -----------------------------------------------------------------------------
#  mola-cio-lio-cli: the offline, lossless CLI app
# -----------------------------------------------------------------------------
find_package(mola_input_rawlog) # optional
find_package(mola_input_rosbag2) # optional
find_package(mola_input_rosbag1) # optional
find_package(mola_input_kitti_dataset) # optional

mola_add_executable(
  TARGET  mola-cio-lio-cli
  SOURCES apps/mola-cio-lio-cli.cpp
  LINK_LIBRARIES
    ${PROJECT_NAME}
    mrpt::mrpt_maps
    CLI11::CLI11
)

foreach(input rawlog rosbag2 rosbag1 kitti_dataset)
  if(mola_input_${input}_FOUND)
    string(TOUPPER ${input} INPUT_UPPER)
    string(REPLACE "_DATASET" "" INPUT_UPPER ${INPUT_UPPER})
    message(STATUS "mola-cio-lio-cli: with mola_input_${input}")
    target_link_libraries(mola-cio-lio-cli mola::mola_input_${input})
    target_compile_definitions(mola-cio-lio-cli PRIVATE HAVE_MOLA_INPUT_${INPUT_UPPER})
  else()
    message(STATUS "mola-cio-lio-cli: without mola_input_${input}")
  endif()
endforeach()

# -----------------------------------------------------------------------------
#  ROS2
# -----------------------------------------------------------------------------
if(DETECTED_ROS2)
  ament_package()
endif()
