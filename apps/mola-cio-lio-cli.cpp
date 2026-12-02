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
 * @file   mola-cio-lio-cli.cpp
 * @brief  main() for the offline, loss-free CIO-LIO CLI.
 *
 * Same flags and dataset sources as the other wrappers' offline CLIs (and as
 * mola-lidar-odometry-cli where they overlap), and the same no-drop idiom:
 * feed one observation, wait until the module is idle, feed the next.
 */

#include <mola_cio_lio_wrapper/CioLioOdometry.h>
#include <mola_kernel/interfaces/OfflineDatasetSource.h>
#include <mola_kernel/pretty_print_exception.h>
#include <mola_yaml/yaml_helpers.h>
#include <mrpt/core/Clock.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/system/datetime.h>
#include <mrpt/system/filesystem.h>
#include <mrpt/system/os.h>
#include <mrpt/system/progress.h>
#include <sys/resource.h>

#include <CLI/CLI.hpp>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#if defined(HAVE_MOLA_INPUT_RAWLOG)
#include <mola_input_rawlog/RawlogDataset.h>
#endif

#if defined(HAVE_MOLA_INPUT_ROSBAG2)
#include <mola_input_rosbag2/Rosbag2Dataset.h>
#endif

#if defined(HAVE_MOLA_INPUT_ROSBAG1)
#include <mola_input_rosbag1/Rosbag1Dataset.h>
#endif

#if defined(HAVE_MOLA_INPUT_KITTI)
#include <mola_input_kitti_dataset/KittiOdometryDataset.h>
#endif

namespace
{
struct Cli
{
  CLI::App cmd{"mola-cio-lio-cli"};

  std::string argYAML;
  std::string arg_verbosity_level{"INFO"};
  std::string arg_plugins;
  std::string arg_outPath{"output-trajectory.txt"};
  int arg_firstN{0};

  std::string argRawlog;
  std::string argRosbag2;
  std::string argRosbag1;
  std::string argKittiSeq;
  std::string arg_lidarTopic{"/lidar"};
  std::string arg_imuTopic{"/imu"};

  bool arg_syntheticImu{false};
  std::string arg_syntheticImuLabel{"imu"};

  CLI::Option * optVerbosity{nullptr};
  CLI::Option * optPlugins{nullptr};
  CLI::Option * optOutPath{nullptr};
  CLI::Option * optFirstN{nullptr};
  CLI::Option * optRawlog{nullptr};
  CLI::Option * optRosbag2{nullptr};
  CLI::Option * optRosbag1{nullptr};
  CLI::Option * optKittiSeq{nullptr};

  Cli()
  {
    cmd.add_option("-c,--config", argYAML, "Input CIO-LIO pipeline YAML config file (required)")
      ->required();
    optVerbosity = cmd.add_option(
      "-v,--verbosity", arg_verbosity_level,
      "Verbosity level: ERROR|WARN|INFO|DEBUG {Default: INFO}");
    optPlugins = cmd.add_option(
      "-l,--load-plugins", arg_plugins,
      "One or more {comma separated} *.so files to load as plugins");
    optOutPath = cmd.add_option(
      "--output-tum-path", arg_outPath,
      "Save the estimated path as a TXT file using the TUM file format (see evo docs)");
    optFirstN = cmd.add_option(
      "--only-first-n", arg_firstN, "Run for the first N steps only (0=default, not used)");

#if defined(HAVE_MOLA_INPUT_RAWLOG)
    optRawlog = cmd.add_option(
      "--input-rawlog", argRawlog,
      "INPUT DATASET: rawlog. Input dataset in rawlog format (*.rawlog)");
#endif
#if defined(HAVE_MOLA_INPUT_ROSBAG2)
    optRosbag2 = cmd.add_option(
      "--input-rosbag2", argRosbag2,
      "INPUT DATASET: rosbag2. Input dataset in rosbag2 format (comma-separated parts)");
#endif
#if defined(HAVE_MOLA_INPUT_ROSBAG1)
    optRosbag1 = cmd.add_option(
      "--input-rosbag1", argRosbag1,
      "INPUT DATASET: rosbag1. Input dataset in ROS 1 bag format (comma-separated bags)");
#endif
    cmd.add_option(
      "--lidar-topic", arg_lidarTopic, "Only for rosbag input: the LiDAR point cloud topic name.");
    cmd.add_option("--imu-topic", arg_imuTopic, "Only for rosbag input: the IMU topic name.");
#if defined(HAVE_MOLA_INPUT_KITTI)
    optKittiSeq = cmd.add_option(
      "--input-kitti-seq", argKittiSeq,
      "INPUT DATASET: KITTI odometry sequence 00|01|... (from $KITTI_BASE_DIR); always gets a "
      "synthetic IMU");
#endif
    cmd.add_flag(
      "--synthetic-imu", arg_syntheticImu,
      "Interleave a synthetic, stationary IMU reading before each LiDAR scan, for LiDAR-only "
      "datasets");
    cmd.add_option(
      "--synthetic-imu-label", arg_syntheticImuLabel,
      "Sensor label of the synthetic IMU readings (default: imu). A label the pipeline's "
      "imu_sensor_label matches instead of the real IMU's replaces the real IMU (ablation)");
  }

  static bool isSet(const CLI::Option * o) { return o != nullptr && o->count() > 0; }
};

/// Turns "a,b,c" into a YAML scalar or sequence, for multi-part bags.
std::string bagsAsYaml(const std::string & commaSeparated)
{
  std::vector<std::string> parts;
  mrpt::system::tokenize(commaSeparated, ",", parts);
  ASSERT_(!parts.empty());
  if (parts.size() == 1) {
    return "'" + mrpt::system::trim(parts[0]) + "'";
  }
  std::string out;
  for (const auto & p : parts) {
    out += "\n        - '" + mrpt::system::trim(p) + "'";
  }
  return out;
}

/// Same sensor entries and env var names as the other wrappers' CLIs and as
/// mola-lidar-odometry-cli, so the dataset profiles work unchanged.
std::string rosbagSensorsYaml(const Cli & cli)
{
  return mrpt::format(
    R""""(
      base_link_frame_id: "${MOLA_TF_BASE_LINK|base_link}"
      sensors:
        - topic: '%s'
          type: CObservationPointCloud
          sensorLabel: lidar
          fixed_sensor_pose: "${LIDAR_POSE_X|0} ${LIDAR_POSE_Y|0} ${LIDAR_POSE_Z|0} ${LIDAR_POSE_YAW|0} ${LIDAR_POSE_PITCH|0} ${LIDAR_POSE_ROLL|0}"
          use_fixed_sensor_pose: ${MOLA_USE_FIXED_LIDAR_POSE|false}
        - topic: '%s'
          type: CObservationIMU
          sensorLabel: imu
          fixed_sensor_pose: "${IMU_POSE_X|0} ${IMU_POSE_Y|0} ${IMU_POSE_Z|0} ${IMU_POSE_YAW|0} ${IMU_POSE_PITCH|0} ${IMU_POSE_ROLL|0}"
          use_fixed_sensor_pose: ${MOLA_USE_FIXED_IMU_POSE|false}
)"""",
    cli.arg_lidarTopic.c_str(), cli.arg_imuTopic.c_str());
}

#if defined(HAVE_MOLA_INPUT_RAWLOG)
std::shared_ptr<mola::OfflineDatasetSource> dataset_from_rawlog(
  const std::string & rawlogFile, const mrpt::system::VerbosityLevel logLevel)
{
  auto o = std::make_shared<mola::RawlogDataset>();
  o->setMinLoggingLevel(logLevel);
  o->initialize(mola::Yaml::FromText(mola::parse_yaml(mrpt::format(
    R""""(
    params:
      rawlog_filename: '%s'
      read_all_first: true
)"""",
    rawlogFile.c_str()))));
  return o;
}
#endif

#if defined(HAVE_MOLA_INPUT_ROSBAG2)
std::shared_ptr<mola::OfflineDatasetSource> dataset_from_rosbag2(
  const Cli & cli, const mrpt::system::VerbosityLevel logLevel)
{
  auto o = std::make_shared<mola::Rosbag2Dataset>();
  o->setMinLoggingLevel(logLevel);
  o->initialize(mola::Yaml::FromText(mola::parse_yaml(
    "\n    params:\n      rosbag_filename: " + bagsAsYaml(cli.argRosbag2) +
    rosbagSensorsYaml(cli))));
  return o;
}
#endif

#if defined(HAVE_MOLA_INPUT_ROSBAG1)
std::shared_ptr<mola::OfflineDatasetSource> dataset_from_rosbag1(
  const Cli & cli, const mrpt::system::VerbosityLevel logLevel)
{
  auto o = std::make_shared<mola::Rosbag1Dataset>();
  o->setMinLoggingLevel(logLevel);
  o->initialize(mola::Yaml::FromText(mola::parse_yaml(
    "\n    params:\n      rosbag_filename: " + bagsAsYaml(cli.argRosbag1) +
    rosbagSensorsYaml(cli))));
  return o;
}
#endif

/** For LiDAR-only datasets (KITTI, synthetic rawlogs): one stationary, level
 * IMU reading 1 ms before each scan, so that the motion estimate comes from
 * the LiDAR alone. Same technique and constant as the DLIO, Fast-LIO2 and
 * GLIM wrappers, so that IMU-less datasets are fed identically to all.
 * Each synthetic reading is its own dataset entry, since the main loop takes
 * one observation per entry. */
class WithSyntheticImu : public mola::OfflineDatasetSource
{
public:
  explicit WithSyntheticImu(
    std::shared_ptr<mola::OfflineDatasetSource> inner, std::string label = "imu")
  : inner_(std::move(inner)), label_(std::move(label))
  {
  }

  size_t datasetSize() const override { return 2 * inner_->datasetSize(); }

  mrpt::obs::CSensoryFrame::Ptr datasetGetObservations(size_t timestep) const override
  {
    const size_t realIdx = timestep / 2;
    if (timestep % 2 == 1) {
      return inner_->datasetGetObservations(realIdx);
    }

    auto sf = mrpt::obs::CSensoryFrame::Create();
    const auto realSf = inner_->datasetGetObservations(realIdx);
    const auto lidarObs = realSf->getObservationByClass<mrpt::obs::CObservationPointCloud>();
    if (!lidarObs) {
      return sf;
    }

    // Clamped at 0: a sequence-relative clock may start at exactly zero.
    const double lidarT = mrpt::Clock::toDouble(lidarObs->timestamp);
    auto imu = mrpt::obs::CObservationIMU::Create();
    imu->sensorLabel = label_;
    imu->timestamp = mrpt::Clock::fromDouble(std::max(0.0, lidarT - 0.001));
    imu->set(mrpt::obs::IMU_X_ACC, 0.0);
    imu->set(mrpt::obs::IMU_Y_ACC, 0.0);
    imu->set(mrpt::obs::IMU_Z_ACC, kGravity);
    imu->set(mrpt::obs::IMU_WX, 0.0);
    imu->set(mrpt::obs::IMU_WY, 0.0);
    imu->set(mrpt::obs::IMU_WZ, 0.0);
    sf->insert(imu);
    return sf;
  }

  bool hasGroundTruthTrajectory() const override { return inner_->hasGroundTruthTrajectory(); }
  mola::trajectory_t getGroundTruthTrajectory() const override
  {
    return inner_->getGroundTruthTrajectory();
  }

private:
  static constexpr double kGravity = 9.80665;
  std::shared_ptr<mola::OfflineDatasetSource> inner_;
  std::string label_;
};

#if defined(HAVE_MOLA_INPUT_KITTI)
std::shared_ptr<mola::OfflineDatasetSource> dataset_from_kitti(
  const std::string & kittiSeqNumber, const mrpt::system::VerbosityLevel logLevel)
{
  auto o = std::make_shared<mola::KittiOdometryDataset>();
  o->setMinLoggingLevel(logLevel);
  o->initialize(mola::Yaml::FromText(mola::parse_yaml(mrpt::format(
    R""""(
    params:
      base_dir: ${KITTI_BASE_DIR}
      sequence: '%s'
      time_warp_scale: 1.0
      clouds_as_organized_points: false
      publish_lidar: true
      publish_image_0: false
      publish_image_1: false
      publish_ground_truth: true
)"""",
    kittiSeqNumber.c_str()))));
  return std::make_shared<WithSyntheticImu>(o);
}
#endif

void mola_signal_handler(int s)
{
  std::cerr << "Caught signal " << s << ". Shutting down...\n";
  exit(0);  // NOLINT
}

void mola_install_signal_handler()
{
  struct sigaction sigIntHandler
  {
  };
  sigIntHandler.sa_handler = &mola_signal_handler;
  sigemptyset(&sigIntHandler.sa_mask);
  sigIntHandler.sa_flags = 0;
  sigaction(SIGINT, &sigIntHandler, nullptr);
}

void waitUntilIdle(const mola::CioLioOdometry & odom)
{
  while (odom.isBusy()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}

int main_odometry(Cli & cli)
{
  auto ciolio = mola::CioLioOdometry::Create();

  mrpt::system::VerbosityLevel logLevel = ciolio->getMinLoggingLevel();
  if (Cli::isSet(cli.optVerbosity)) {
    using vl = mrpt::typemeta::TEnumType<mrpt::system::VerbosityLevel>;
    logLevel = vl::name2value(cli.arg_verbosity_level);
    ciolio->setVerbosityLevel(logLevel);
  }

  // No 'raw_data_source': observations are fed directly below.
  ciolio->initialize(mola::load_yaml_file(cli.argYAML));

  std::shared_ptr<mola::OfflineDatasetSource> dataset;
#if defined(HAVE_MOLA_INPUT_RAWLOG)
  if (!dataset && Cli::isSet(cli.optRawlog)) {
    dataset = dataset_from_rawlog(cli.argRawlog, logLevel);
  }
#endif
#if defined(HAVE_MOLA_INPUT_ROSBAG2)
  if (!dataset && Cli::isSet(cli.optRosbag2)) {
    dataset = dataset_from_rosbag2(cli, logLevel);
  }
#endif
#if defined(HAVE_MOLA_INPUT_ROSBAG1)
  if (!dataset && Cli::isSet(cli.optRosbag1)) {
    dataset = dataset_from_rosbag1(cli, logLevel);
  }
#endif
#if defined(HAVE_MOLA_INPUT_KITTI)
  if (!dataset && Cli::isSet(cli.optKittiSeq)) {
    dataset = dataset_from_kitti(cli.argKittiSeq, logLevel);
  }
#endif
  if (!dataset) {
    THROW_EXCEPTION("At least one of the dataset input CLI flags must be defined. Use --help.");
  }

  if (cli.arg_syntheticImu && !std::dynamic_pointer_cast<WithSyntheticImu>(dataset)) {
    dataset = std::make_shared<WithSyntheticImu>(dataset, cli.arg_syntheticImuLabel);
  }

  const bool saveOutput = Cli::isSet(cli.optOutPath);
  if (saveOutput && dataset->hasGroundTruthTrajectory()) {
    using namespace std::string_literals;
    const auto gtOutFile = mrpt::system::fileNameChangeExtension(cli.arg_outPath, "") + "_gt."s +
                           mrpt::system::extractFileExtension(cli.arg_outPath);
    std::cout << "Ground truth available. Saving it to: " << gtOutFile << "\n";
    dataset->getGroundTruthTrajectory().saveToTextFile_TUM(gtOutFile);
  }

  const double tStart = mrpt::Clock::nowDouble();

  size_t lastDatasetEntry = dataset->datasetSize();
  if (Cli::isSet(cli.optFirstN)) {
    lastDatasetEntry = static_cast<size_t>(cli.arg_firstN);
  }
  mrpt::keep_min(lastDatasetEntry, dataset->datasetSize());

  size_t nLidarFed = 0;
  size_t cnt = 0;
  std::cout << "\n";  // Needed for the VT100 codes below.

  for (size_t i = 0; i < lastDatasetEntry; i++) {
    const auto sf = dataset->datasetGetObservations(i);
    ASSERT_(sf);

    mrpt::obs::CObservation::Ptr obs =
      sf->getObservationByClass<mrpt::obs::CObservationPointCloud>();
    if (!obs) {
      obs = sf->getObservationByClass<mrpt::obs::CObservationIMU>();
    }
    if (!obs) {
      continue;
    }
    if (obs->GetRuntimeClass() == CLASS_ID(mrpt::obs::CObservationPointCloud)) {
      nLidarFed++;
    }

    ciolio->onNewObservation(obs);

    // No-drop guarantee: the scan(s) this observation released are fully
    // processed before the next observation is fed.
    waitUntilIdle(*ciolio);

    if (cnt++ % 500 == 0) {
      const size_t N = (dataset->datasetSize() - 1);
      const double pc = N > 0 ? static_cast<double>(i) / static_cast<double>(N) : 1.0;
      const double tNow = mrpt::Clock::nowDouble();
      const double ETA = pc > 0 ? (tNow - tStart) * (1.0 / pc - 1) : .0;
      const double totalTime = ETA + (tNow - tStart);
      std::cout << "\033[A\33[2KT\r" << mrpt::system::progress(pc, 30)
                << mrpt::format(
                     " %6zu/%6zu (%.02f%%) ETA=%s/T=%s | scans fed=%zu\n", i, N, 100 * pc,
                     mrpt::system::formatTimeInterval(ETA).c_str(),
                     mrpt::system::formatTimeInterval(totalTime).c_str(), nLidarFed);
      std::cout.flush();
    }
  }

  // Scans the IMU stream never covered (the last one, or all those after an
  // IMU stream that ends early).
  ciolio->flushPendingScans();
  waitUntilIdle(*ciolio);

  const double tTotal = mrpt::Clock::nowDouble() - tStart;
  const auto st = ciolio->runStats();
  const size_t nScans = st.scans_ok + st.scans_failed;
  rusage usage{};
  getrusage(RUSAGE_SELF, &usage);

  std::cout << "\nDone. Dataset entries processed: " << lastDatasetEntry
            << ", LiDAR scans fed: " << nLidarFed << "\n";
  std::cout << mrpt::format(
    "CIOLIO_STATS scans_ok=%zu scans_failed=%zu scans_out_of_order=%zu lio_wall_ms_mean=%.3f "
    "lio_cpu_ms_mean=%.3f "
    "lio_wall_ms_max=%.1f run_wall_s=%.2f peak_rss_mib=%.1f\n",
    st.scans_ok, st.scans_failed, st.scans_out_of_order,
    nScans ? st.wall_ms_sum / static_cast<double>(nScans) : 0.0,
    nScans ? st.cpu_ms_sum / static_cast<double>(nScans) : 0.0, st.wall_ms_max, tTotal,
    static_cast<double>(usage.ru_maxrss) / 1024.0);

  if (saveOutput) {
    std::cout << "Saving estimated path in TUM format to: " << cli.arg_outPath << "\n";
    ciolio->estimatedTrajectory().saveToTextFile_TUM(cli.arg_outPath);
  }
  return 0;
}

}  // namespace

int main(int argc, char ** argv)
{
  try {
    Cli cli;
    CLI11_PARSE(cli.cmd, argc, argv);

    if (Cli::isSet(cli.optPlugins)) {
      std::string errMsg;
      std::cout << "Loading plugin(s): " << cli.arg_plugins << "\n";
      if (!mrpt::system::loadPluginModules(cli.arg_plugins, errMsg)) {
        std::cerr << errMsg << std::endl;
        return 1;
      }
    }

    mola_install_signal_handler();
    return main_odometry(cli);
  } catch (std::exception & e) {
    mola::pretty_print_exception(e, "Exit due to exception:");
    return 1;
  }
}
