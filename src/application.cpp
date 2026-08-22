#include "application.hpp"
#include "experiment.hpp"
#include "output.hpp"

#include <json.hpp>

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

using nlohmann::json;
namespace fs = std::filesystem;

namespace {

void usage() {
  std::cout << "Usage: navsim [--config config/imus.json] [--out results] "
               "[--imu all|NAME] [--mode both|ins|ekf] "
               "[--gnss-interval seconds]\n";
}

nav::Vec3 vec_from_json(const json& j) {
  return nav::Vec3(j.at(0).get<double>(), j.at(1).get<double>(),
                   j.at(2).get<double>());
}

void print_summary(const std::vector<nav::ExperimentResult>& rs) {
  std::cout << "\n=== Results ===\n";
  std::cout << "IMU          mode  posHorRMS(m) pos3dRMS(m) velH(m/s) "
               "roll/pitch/yaw RMS(deg)\n";
  for (const auto& r : rs) {
    const nav::Metrics& m = r.metrics;
    const double vel_hor = std::hypot(m.vel_n_rms, m.vel_e_rms);
    std::cout.precision(4);
    std::cout << std::left << std::setw(12) << r.imu << std::setw(6) << r.mode
              << std::fixed << std::setw(13) << m.pos_hor_rms << std::setw(11)
              << m.pos_3d_rms << std::setw(10) << vel_hor << std::setw(8)
              << m.att_roll_rms << " / " << m.att_pitch_rms << " / "
              << m.att_yaw_rms << "\n";
  }
}

}  // namespace

int nav::NavigationApplication::run(int argc, char** argv) const {
  std::string config_path = "config/imus.json";
  std::string out_dir = "results";
  std::string imu_filter = "all";
  std::string mode_filter = "both";
  std::string bias_estimator_override;
  double gnss_interval_override = -1.0;
  double max_duration_s = 0.0;

  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--config" && i + 1 < argc) config_path = argv[++i];
    else if (a == "--out" && i + 1 < argc) out_dir = argv[++i];
    else if (a == "--imu" && i + 1 < argc) imu_filter = argv[++i];
    else if (a == "--mode" && i + 1 < argc) mode_filter = argv[++i];
    else if (a == "--bias-estimator" && i + 1 < argc) bias_estimator_override = argv[++i];
    else if (a == "--gnss-interval" && i + 1 < argc) gnss_interval_override = std::stod(argv[++i]);
    else if (a == "--duration" && i + 1 < argc) max_duration_s = std::stod(argv[++i]);
    else if (a == "--help" || a == "-h") { usage(); return 0; }
  }

  std::ifstream cf(config_path);
  if (!cf) {
    std::cerr << "cannot open config: " << config_path << "\n";
    usage();
    return 1;
  }
  json config = json::parse(cf);
  const std::string gnss_path = config.at("gnss_pos").get<std::string>();
  const std::string gnss_format = config.value("gnss_format", "position");
  const double gnss_time_offset_s = config.value("gnss_time_offset_s", 0.0);

  // 顶层 "engine"（可选）：作为每个 IMU 的引擎默认参数。
  nav::EngineConfig engine_defaults;
  if (config.contains("engine")) {
    const json& e = config["engine"];
    if (e.contains("gnss_latency_s"))
      engine_defaults.gnss_latency_s = e.at("gnss_latency_s").get<double>();
    if (e.contains("gnss_update_interval_s"))
      engine_defaults.gnss_update_interval_s =
          e.at("gnss_update_interval_s").get<double>();
    if (e.contains("vel_std_ms"))
      engine_defaults.vel_std_ms = e.at("vel_std_ms").get<double>();
    if (e.contains("use_gnss_vel"))
      engine_defaults.use_gnss_vel = e.at("use_gnss_vel").get<bool>();
    if (e.contains("gate_nis_pos"))
      engine_defaults.gate_nis_pos = e.at("gate_nis_pos").get<double>();
    if (e.contains("gate_nis_vel"))
      engine_defaults.gate_nis_vel = e.at("gate_nis_vel").get<double>();
    if (e.contains("min_pos_std_m"))
      engine_defaults.min_pos_std_m = e.at("min_pos_std_m").get<double>();
    if (e.contains("gate_reject_factor"))
      engine_defaults.gate_reject_factor =
          e.at("gate_reject_factor").get<double>();
    if (e.contains("warmup_updates"))
      engine_defaults.warmup_updates = e.at("warmup_updates").get<int>();
    if (e.contains("max_outage_s"))
      engine_defaults.max_outage_s = e.at("max_outage_s").get<double>();
    if (e.contains("max_consecutive_reject"))
      engine_defaults.max_consecutive_reject =
          e.at("max_consecutive_reject").get<int>();
    if (e.contains("bias_estimator")) {
      const std::string method = e.at("bias_estimator").get<std::string>();
      engine_defaults.bias_align.estimator = method == "mean" ? nav::BiasEstimator::Mean :
          (method == "zero" ? nav::BiasEstimator::Zero : nav::BiasEstimator::Robust);
    }
    const auto bias_number = [&](const char* key, double& value) {
      if (e.contains(key)) value = e.at(key).get<double>();
    };
    bias_number("static_speed_threshold_ms", engine_defaults.bias_align.truth_speed_threshold_ms);
    bias_number("static_gyro_threshold_rad_s", engine_defaults.bias_align.gyro_motion_threshold_rad_s);
    bias_number("static_accel_threshold_ms2", engine_defaults.bias_align.accel_motion_threshold_ms2);
    bias_number("static_motion_confirm_s", engine_defaults.bias_align.motion_confirm_s);
    bias_number("bias_mad_gate", engine_defaults.bias_align.mad_gate);
  }
  if (!bias_estimator_override.empty()) {
    engine_defaults.bias_align.estimator = bias_estimator_override == "mean"
        ? nav::BiasEstimator::Mean
        : (bias_estimator_override == "zero" ? nav::BiasEstimator::Zero
                                               : nav::BiasEstimator::Robust);
  }
  if (gnss_interval_override >= 0.0)
    engine_defaults.gnss_update_interval_s = gnss_interval_override;
  if (engine_defaults.gnss_update_interval_s < 0.0)
    throw std::runtime_error("gnss_update_interval_s must be >= 0");

  std::vector<nav::ImuConfig> imus;
  for (const auto& j : config.at("imus")) {
    nav::ImuConfig c;
    c.name = j.at("name").get<std::string>();
    c.dir = j.at("dir").get<std::string>();
    c.imu_path = j.value("imu_path", "");
    c.imu_format = j.value("imu_format", "increment");
    c.truth_path = j.value("truth_path", "");
    c.gnss_reference_for_error = j.value("gnss_reference_for_error", false);
    c.lever = vec_from_json(j.at("lever_arm"));
    c.ekf.arw_deg_sqrthr = j.at("arw_deg_sqrthr").get<double>();
    c.ekf.vrw_m_s_sqrthr = j.at("vrw_m_s_sqrthr").get<double>();
    c.ekf.gyro_bias_std_deg_hr = j.at("gyro_bias_std_deg_hr").get<double>();
    c.ekf.accel_bias_std_mgal = j.at("accel_bias_std_mgal").get<double>();
    c.ekf.corr_time_hr = j.at("corr_time_hr").get<double>();
    c.engine = engine_defaults;
    c.align_auto = j.value("align", "auto") == "auto";
    c.evaluation_truth_init = j.value("evaluation_truth_init", false);
    if (j.contains("initial_gyro_bias_deg_s") || j.contains("initial_accel_bias_ms2")) {
      const auto gyro_deg_s = vec_from_json(j.value("initial_gyro_bias_deg_s", json::array({0, 0, 0})));
      c.initial_bg = gyro_deg_s * nav::DEG2RAD;
      c.initial_ba = vec_from_json(j.value("initial_accel_bias_ms2", json::array({0, 0, 0})));
      c.use_initial_bias_override = true;
    }
    if (j.contains("calib")) {
      const json& cc = j["calib"];
      const auto vec_or_zero = [](const json& v) -> nav::Vec3 {
        return v.is_array() ? vec_from_json(v) : nav::Vec3::Zero();
      };
      c.calib.sg = vec_or_zero(cc.value("sg", json::array({0, 0, 0})));
      c.calib.mg = vec_or_zero(cc.value("mg", json::array({0, 0, 0})));
      c.calib.sa = vec_or_zero(cc.value("sa", json::array({0, 0, 0})));
      c.calib.ma = vec_or_zero(cc.value("ma", json::array({0, 0, 0})));
    }
    imus.push_back(c);
  }

  std::vector<std::string> modes;
  if (mode_filter == "both") modes = {"ins", "ekf"};
  else modes = {mode_filter};

  fs::create_directories(out_dir);
  std::vector<nav::ExperimentResult> results;

  for (const auto& imu : imus) {
    if (imu_filter != "all" && imu.name != imu_filter) continue;
    for (const auto& mode : modes) {
      std::cout << "running " << imu.name << " [" << mode << "] ...\n";
      auto r = nav::run_experiment(imu, mode, gnss_path, gnss_format,
                                   gnss_time_offset_s, max_duration_s);
      std::cout << "  filter: updates=" << r.stats.updates
                << " accepted=" << r.stats.accepted
                << " soft=" << r.stats.soft_scaled
                << " rejected=" << r.stats.rejected
                << " reinit=" << r.stats.reinit_count << "\n";
      const std::string prefix = out_dir + "/" + imu.name + "_" + mode;
      nav::write_trajectory_csv(prefix + ".csv", r);
      nav::write_error_csv(prefix + "_error.csv", r);
      if (mode == "ins") {
        // Keep a per-IMU diagnostic file for batch runs.  A single-IMU pure
        // INS run also receives the requested conventional filename.
        nav::write_ins_result_txt(out_dir + "/" + imu.name +
                                  "_ins_result.txt", r);
        if (imu_filter != "all")
          nav::write_ins_result_txt(out_dir + "/ins_result.txt", r);
      }
      results.push_back(std::move(r));
    }
  }

  nav::write_summary_csv(out_dir + "/summary.csv", results);
  nav::write_summary_json(out_dir + "/summary.json", results);
  nav::write_geojson(out_dir + "/trajectories.geojson", results);

  print_summary(results);
  std::cout << "\noutputs written to: " << out_dir << "\n";
  return 0;
}
