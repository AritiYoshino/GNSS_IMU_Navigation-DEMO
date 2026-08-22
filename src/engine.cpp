#include "engine.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace nav {

GnssInsEngine::GnssInsEngine(const EkfConfig& ekf_cfg, const EngineConfig& cfg)
    : ekf_cfg_(ekf_cfg), cfg_(cfg), ekf_(ekf_cfg) {}

void GnssInsEngine::init(const std::vector<ImuSample>& imu,
                         const std::vector<GnssSample>& gnss,
                         const std::vector<TruthSample>& truth,
                         const Vec3& lever_arm) {
  if (imu.empty() || gnss.empty())
    throw std::runtime_error("engine: empty input data");

  // 初始对准：评测模式用真值姿态，工程模式用自主对准（调平 + GNSS 航向）。
  InitState init = cfg_.use_truth_align
                       ? align(imu, gnss, truth, lever_arm, cfg_.bias_align,
                               &bias_diagnostics_)
                       : align_auto(imu, gnss, truth, lever_arm, cfg_.bias_align,
                                    &bias_diagnostics_);
  if (cfg_.use_initial_bias_override) {
    init.bg = cfg_.initial_bg;
    init.ba = cfg_.initial_ba;
    // Report the bias actually injected into the INS, not the discarded
    // robust-static estimate that was used to form the diagnostic.
    bias_diagnostics_.bg = init.bg;
    bias_diagnostics_.ba = init.ba;
  }
  std::cout << std::fixed << std::setprecision(3)
            << "  static bias diagnostics: start=" << bias_diagnostics_.t_start
            << " s, end=" << bias_diagnostics_.t_end << " s, duration="
            << bias_diagnostics_.t_end - bias_diagnostics_.t_start << " s, samples="
            << bias_diagnostics_.samples << ", rate=" << bias_diagnostics_.sample_rate_hz
            << " Hz, quality=" << bias_diagnostics_.quality << "\n"
            << "  gyro mean/std [rad/s]: " << bias_diagnostics_.gyro_mean.transpose()
            << " / " << bias_diagnostics_.gyro_std.transpose()
            << "; mean SE [deg/h]: "
            << (bias_diagnostics_.gyro_mean_se * RAD2DEG * 3600.0).transpose() << "\n"
            << "  accel mean/std [m/s^2]: " << bias_diagnostics_.accel_mean.transpose()
            << " / " << bias_diagnostics_.accel_std.transpose()
            << "; mean SE [mGal]: " << (bias_diagnostics_.accel_mean_se * 1e5).transpose() << "\n"
            << "  bg [deg/h]: " << (bias_diagnostics_.bg * RAD2DEG * 3600.0).transpose()
            << "; ba [mGal]: " << (bias_diagnostics_.ba * 1e5).transpose() << "\n";
  if (cfg_.evaluation_truth_init && !truth.empty()) {
    const TruthSample& t0 = truth.front();
    init.llh = t0.llh;
    init.vn = t0.vn;
    init.qbn = Quat(euler2dcm(t0.euler[0], t0.euler[1], t0.euler[2]));
  }
  ins_ = Ins(init, cfg_.calib);
  ref_llh_ = gnss.front().llh;
  lever_arm_ = lever_arm;

  // 重置 EKF：初始位置/速度/姿态不确定性按配置填入。
  ekf_ = Ekf(ekf_cfg_);
  ekf_.reset(cfg_.init_pos_std, cfg_.init_vel_std,
             cfg_.init_att_std * DEG2RAD);

  gnss_queue_.clear();
  snapshots_.clear();
  t_last_gnss_ = -1e9;
  t_last_scheduled_gnss_ = -1e9;
  consecutive_reject_ = 0;
  stats_ = EngineStats{};
  status_ = EngineStatus::Running;

  // 离线回放模式：把全部 GNSS 量测压入队列，随 IMU 时间流逐步消费。
  for (const auto& g : gnss) enqueue_gnss_if_due(g);

  next_out_ = std::ceil(imu.front().t);
  out_ready_ = true;
}

void GnssInsEngine::process_gnss(const GnssSample& g) {
  enqueue_gnss_if_due(g);
}

void GnssInsEngine::enqueue_gnss_if_due(const GnssSample& g) {
  const double interval = std::max(0.0, cfg_.gnss_update_interval_s);
  if (t_last_scheduled_gnss_ > -1e8 && interval > 0.0 &&
      g.t < t_last_scheduled_gnss_ + interval - 1e-9) {
    ++stats_.gnss_skipped;
    return;
  }
  gnss_queue_.push_back(g);
  t_last_scheduled_gnss_ = g.t;
}

bool GnssInsEngine::process_imu(const ImuSample& s) {
  // 1) 机械编排：姿态 -> 速度 -> 位置。
  ins_.step(s);
  ++stats_.imu_count;

  // 2) EKF 时间更新（与 IMU 同频率）。
  ekf_.predict(ins_.last_f_n(), ins_.last_C_bn(), ins_.last_w_in_n(),
               ins_.last_w_en_n(), ins_.last_dt());

  // 3) 消费“到期”的 GNSS 量测：
  //    量测在“g.t + latency”之后才可用（模拟解算/传输延迟）；
  //    到点时用 t_fix = g.t 时刻的历史状态快照计算新息，
  //    再把修正反馈到当前状态（小延迟下近似成立）。
  if (cfg_.enable_gnss) {
    while (!gnss_queue_.empty() &&
           gnss_queue_.front().t + cfg_.gnss_latency_s <= s.t + 1e-9) {
      const GnssSample g = gnss_queue_.front();
      gnss_queue_.pop_front();
      const GnssSample* next =
          gnss_queue_.empty() ? nullptr : &gnss_queue_.front();
      apply_gnss(g, next);
      ++stats_.gnss_processed;
    }
  }

  // 4) GNSS 中断状态：距最近一次量测超过 max_outage_s 判定为中断，
  //    期间滤波器只传播不更新（新量测到达后自动恢复）。
  stats_.last_gnss_age_s = s.t - t_last_gnss_;
  if (cfg_.enable_gnss && t_last_gnss_ > -1e8 &&
      stats_.last_gnss_age_s > cfg_.max_outage_s) {
    status_ = EngineStatus::GnssOutage;
  } else {
    status_ = EngineStatus::Running;
  }

  // 5) 1 Hz 整秒输出：保存状态快照（供延迟补偿），并通知上层输出轨迹点。
  if (out_ready_ && s.t >= next_out_ - 1e-9) {
    snapshot();
    next_out_ += 1.0;
    return true;
  }
  return false;
}

void GnssInsEngine::apply_gnss(const GnssSample& g, const GnssSample* next) {
  // 延迟补偿：量测 g 对应 t_fix = g.t 时刻的系统状态。
  // 若配置了延迟，则用 g.t 附近的历史快照计算新息，而不是拿当前状态
  // 与历史量测硬比；反馈仍施加到当前状态（小延迟下近似成立）。
  const double t_fix = g.t;
  const Snapshot* snap =
      (cfg_.gnss_latency_s > 0.0) ? find_snapshot(t_fix) : nullptr;

  const Vec3 p_imu = snap ? llh2ned(snap->llh, ref_llh_)
                          : llh2ned(ins_.state().llh, ref_llh_);
  const Vec3 v_imu = snap ? snap->vn : ins_.state().vn;
  const Mat3 C_bn = snap ? snap->C_bn : ins_.last_C_bn();
  const Vec3 p_gnss = llh2ned(g.llh, ref_llh_);

  // GNSS 自带标准差可能过于乐观，设置下限避免滤波器过度信任量测、
  // 协方差过早收敛（这是工程中常见的防发散手段）。
  Vec3 pos_std = g.std;
  for (int i = 0; i < 3; ++i)
    pos_std[i] = std::max(pos_std[i], cfg_.min_pos_std_m);

  // GNSS 速度：与“下一个”定位做前向差分（约 1 Hz），与原始实现一致；
  // 前向差分把平均速度对齐到区间前端，加速度段与 INS 瞬时速度更接近。
  Vec3 v_gnss = Vec3::Zero();
  bool has_vel = false;
  if (cfg_.use_gnss_vel && next != nullptr) {
    const double dtg = next->t - g.t;
    if (dtg > 0.05 && dtg < 5.0) {
      v_gnss = (llh2ned(next->llh, ref_llh_) - p_gnss) / dtg;
      has_vel = true;
    }
  }

  // 预热期（前 warmup_updates 次量测）：初始收敛时新息天然偏大，
  // 暂不启用门限，让滤波器全权重收敛；收敛后再启用严格的野值防护。
  const bool warmup = stats_.updates < cfg_.warmup_updates;
  const double gate_pos = warmup ? 1e9 : cfg_.gate_nis_pos;
  const double gate_vel = warmup ? 1e9 : cfg_.gate_nis_vel;
  const double hard_factor = warmup ? 1.0 : cfg_.gate_reject_factor;

  const auto r = ekf_.update(p_imu, v_imu, C_bn, lever_arm_, p_gnss, pos_std,
                             gate_pos, gate_vel, hard_factor,
                             has_vel ? &v_gnss : nullptr, cfg_.vel_std_ms);

  ++stats_.updates;
  if (r.accepted) {
    ekf_.feedback(ins_.state(), ref_llh_);
    ++stats_.accepted;
    if (r.scaled) ++stats_.soft_scaled;
    consecutive_reject_ = 0;
  } else {
    ++stats_.rejected;
    ++consecutive_reject_;
    // 连续野值 / 模型失配：位置可能已发散，扩大初始不确定性重收敛。
    if (consecutive_reject_ >= cfg_.max_consecutive_reject) {
      ekf_.reset(Vec3(2.0, 2.0, 5.0), Vec3(0.5, 0.5, 0.5),
                 Vec3(0.5, 0.5, 2.0) * DEG2RAD);
      ++stats_.reinit_count;
      consecutive_reject_ = 0;
    }
  }

  // 更新“最近 GNSS 时刻/定位”记录（无论本次是否被接受）。
  t_last_gnss_ = g.t;
}

void GnssInsEngine::snapshot() {
  Snapshot s;
  s.t = next_out_;   // 用整秒输出时刻作索引，便于按 GNSS 时间戳查找
  s.llh = ins_.state().llh;
  s.vn = ins_.state().vn;
  s.C_bn = ins_.last_C_bn();
  snapshots_.push_back(s);
  // 只保留“延迟窗口 + 少量余量”内的快照，控制内存占用。
  while (snapshots_.size() > 2 &&
         snapshots_.front().t < s.t - cfg_.gnss_latency_s - 5.0) {
    snapshots_.pop_front();
  }
}

const GnssInsEngine::Snapshot* GnssInsEngine::find_snapshot(double t) const {
  if (snapshots_.empty()) return nullptr;
  const Snapshot* best = nullptr;
  for (const auto& s : snapshots_) {
    if (s.t <= t + 1e-6) best = &s;
    else break;
  }
  return best ? best : &snapshots_.front();
}

}  // namespace nav
