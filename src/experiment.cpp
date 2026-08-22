#include "experiment.hpp"

#include <algorithm>
#include <cmath>

namespace nav {

namespace {

TruthSample interp_truth(const std::vector<TruthSample>& data, double t) {
  auto it = std::upper_bound(data.begin(), data.end(), t,
                             [](double a, const TruthSample& b) { return a < b.t; });
  if (it == data.begin()) return data.front();
  if (it == data.end()) return data.back();
  const TruthSample& b = *it;
  const TruthSample& a = *(it - 1);
  const double k = (b.t > a.t) ? (t - a.t) / (b.t - a.t) : 0.0;
  TruthSample out;
  out.t = t;
  out.llh = a.llh * (1.0 - k) + b.llh * k;
  out.vn = a.vn * (1.0 - k) + b.vn * k;
  out.euler = a.euler * (1.0 - k) + b.euler * k;
  out.euler[2] = wrap_pi(a.euler[2] * (1.0 - k) + b.euler[2] * k);
  return out;
}

TrajectoryPoint state_to_point(const NavState& st) {
  TrajectoryPoint p;
  p.t = st.t;
  p.llh = st.llh;
  p.vn = st.vn;
  dcm2euler(st.qbn.toRotationMatrix(), p.euler[0], p.euler[1], p.euler[2]);
  return p;
}

}  // namespace

ExperimentResult run_experiment(const ImuConfig& cfg, const std::string& mode,
                                const std::string& gnss_path,
                                const std::string& gnss_format,
                                double gnss_time_offset_s,
                                double max_duration_s) {
  const auto imu = cfg.imu_format == "algo_imu" ? load_algo_imu(cfg.imu_path)
                                                   : load_imu(cfg.imu_path.empty() ? cfg.dir + "/" + cfg.name + ".txt" : cfg.imu_path);
  const auto gnss = gnss_format == "gga" ? load_gga(gnss_path, gnss_time_offset_s)
                                           : load_gnss(gnss_path);
  std::vector<TruthSample> truth;
  if (!cfg.gnss_reference_for_error)
    truth = cfg.truth_path.empty() ? load_truth(cfg.dir + "/truth.nav") : load_truth(cfg.truth_path);
  if (cfg.gnss_reference_for_error) truth = gnss_reference(gnss);

  // 组装引擎配置：对准模式 + 标定参数 + 是否启用 GNSS 量测更新。
  EngineConfig eng = cfg.engine;
  eng.calib = cfg.calib;
  eng.evaluation_truth_init = cfg.evaluation_truth_init;
  eng.use_initial_bias_override = cfg.use_initial_bias_override;
  eng.initial_bg = cfg.initial_bg;
  eng.initial_ba = cfg.initial_ba;
  eng.use_truth_align = !cfg.align_auto;
  eng.enable_gnss = (mode == "ekf");   // 纯惯导模式只传播、不更新

  GnssInsEngine engine(cfg.ekf, eng);
  engine.init(imu, gnss, truth, cfg.lever);
  const Vec3 ref = gnss.front().llh;

  ExperimentResult res;
  res.imu = cfg.name;
  res.mode = mode;
  res.reference = cfg.gnss_reference_for_error ? "gnss" : "truth";

  // Error statistics accumulators.
  double n = 0.0;
  double s_pn = 0.0, s_pe = 0.0, s_pd = 0.0, s_hor = 0.0, s_3d = 0.0;
  double s_vn = 0.0, s_ve = 0.0, s_vd = 0.0;
  double s_ar = 0.0, s_ap = 0.0, s_ay = 0.0;
  double max_3d = 0.0;

  for (const auto& s : imu) {
    if (max_duration_s > 0.0 && s.t - imu.front().t > max_duration_s) break;
    // 引擎内部完成：机械编排、EKF 时间更新、到期 GNSS 量测的更新与故障处理。
    const bool epoch = engine.process_imu(s);

    // Compare against reference truth at the current time.
    const TruthSample tr = interp_truth(truth, s.t);
    const Vec3 p_est = llh2ned(engine.state().llh, ref);
    const Vec3 p_tr = llh2ned(tr.llh, ref);
    const Vec3 dp = p_est - p_tr;
    const Vec3 dv = engine.state().vn - tr.vn;
    Vec3 e;
    dcm2euler(engine.state().qbn.toRotationMatrix(), e[0], e[1], e[2]);
    Vec3 de = e - tr.euler;
    de[2] = wrap_pi(de[2]);

    const double hor = std::hypot(dp[0], dp[1]);
    const double d3 = dp.norm();
    s_pn += dp[0] * dp[0];
    s_pe += dp[1] * dp[1];
    s_pd += dp[2] * dp[2];
    s_hor += hor * hor;
    s_3d += d3 * d3;
    s_vn += dv[0] * dv[0];
    s_ve += dv[1] * dv[1];
    s_vd += dv[2] * dv[2];
    if (!cfg.gnss_reference_for_error) {
      s_ar += de[0] * de[0];
      s_ap += de[1] * de[1];
      s_ay += de[2] * de[2];
    }
    max_3d = std::max(max_3d, d3);
    ++n;

    if (epoch) {
      res.traj.push_back(state_to_point(engine.state()));
      res.errors.push_back(ErrorPoint{s.t, dp, dv, de});
      TrajectoryPoint tp;
      tp.t = tr.t;
      tp.llh = tr.llh;
      tp.vn = tr.vn;
      tp.euler = tr.euler;
      res.truth_traj.push_back(tp);
    }
  }

  res.stats = engine.stats();

  Metrics& m = res.metrics;
  m.pos_n_rms = std::sqrt(s_pn / n);
  m.pos_e_rms = std::sqrt(s_pe / n);
  m.pos_d_rms = std::sqrt(s_pd / n);
  m.pos_hor_rms = std::sqrt(s_hor / n);
  m.pos_3d_rms = std::sqrt(s_3d / n);
  m.pos_3d_max = max_3d;
  m.vel_n_rms = std::sqrt(s_vn / n);
  m.vel_e_rms = std::sqrt(s_ve / n);
  m.vel_d_rms = std::sqrt(s_vd / n);
  m.att_roll_rms = cfg.gnss_reference_for_error ? NAN : std::sqrt(s_ar / n) * RAD2DEG;
  m.att_pitch_rms = cfg.gnss_reference_for_error ? NAN : std::sqrt(s_ap / n) * RAD2DEG;
  m.att_yaw_rms = cfg.gnss_reference_for_error ? NAN : std::sqrt(s_ay / n) * RAD2DEG;

  return res;
}

}  // namespace nav
