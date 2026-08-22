#pragma once

#include "align.hpp"
#include "calib.hpp"
#include "ekf.hpp"
#include "engine.hpp"
#include "ins.hpp"

#include <string>
#include <vector>

namespace nav {

struct ImuConfig {
  std::string name;
  std::string dir;  // directory that contains <name>.txt and truth.nav
  std::string imu_path;
  std::string imu_format = "increment";
  std::string truth_path;
  bool gnss_reference_for_error = false;
  Vec3 lever = Vec3::Zero();
  EkfConfig ekf;
  ImuCalib calib;             // IMU 标定参数（标度因数/交叉耦合）
  bool use_initial_bias_override = false;
  Vec3 initial_bg = Vec3::Zero();  // rad/s
  Vec3 initial_ba = Vec3::Zero();  // m/s²
  bool align_auto = true;     // true：自主对准（调平+GNSS航向），false：真值对准
  bool evaluation_truth_init = false;
  EngineConfig engine;        // 引擎运行参数（故障/时间/门限配置）
};

struct Metrics {
  double pos_n_rms = 0.0;
  double pos_e_rms = 0.0;
  double pos_d_rms = 0.0;
  double pos_hor_rms = 0.0;
  double pos_3d_rms = 0.0;
  double pos_3d_max = 0.0;
  double vel_n_rms = 0.0;
  double vel_e_rms = 0.0;
  double vel_d_rms = 0.0;
  double att_roll_rms = 0.0;
  double att_pitch_rms = 0.0;
  double att_yaw_rms = 0.0;
};

struct TrajectoryPoint {
  double t = 0.0;
  Vec3 llh = Vec3::Zero();
  Vec3 vn = Vec3::Zero();
  Vec3 euler = Vec3::Zero();
};

struct ErrorPoint {
  double t = 0.0;
  Vec3 dpos = Vec3::Zero();
  Vec3 dvel = Vec3::Zero();
  Vec3 datt = Vec3::Zero();
};

struct ExperimentResult {
  std::string imu;
  std::string mode;
  std::string reference = "truth";  // truth 或 gnss（误差统计基准）
  Metrics metrics;
  EngineStats stats;                             // 滤波器运行统计
  std::vector<TrajectoryPoint> traj;       // decimated to 1 Hz
  std::vector<ErrorPoint> errors;          // decimated to 1 Hz
  std::vector<TrajectoryPoint> truth_traj; // decimated to 1 Hz
};

// Run one experiment: "ins" = pure inertial, "ekf" = loosely coupled GNSS/INS.
ExperimentResult run_experiment(const ImuConfig& cfg, const std::string& mode,
                                const std::string& gnss_path,
                                const std::string& gnss_format = "position",
                                double gnss_time_offset_s = 0.0,
                                double max_duration_s = 0.0);

}  // namespace nav
