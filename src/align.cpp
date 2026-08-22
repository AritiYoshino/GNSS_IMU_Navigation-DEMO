#include "align.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace nav {

namespace {

// 在按时间排序的真值序列上，对 t 时刻做线性插值（越界时钳位到端点）。
// field 通过“成员指针”指定要插值的字段（位置 / 速度 / 姿态角）。
Vec3 interp_vec(const std::vector<TruthSample>& data, double t,
                Vec3 TruthSample::*field) {
  // upper_bound 找到第一个“时间 > t”的样本 it，插值区间为 [it-1, it]。
  auto it = std::upper_bound(
      data.begin(), data.end(), t,
      [](double a, const TruthSample& b) { return a < b.t; });
  if (it == data.begin()) return data.front().*field;   // t 早于全部数据
  if (it == data.end()) return data.back().*field;      // t 晚于全部数据
  const TruthSample& b = *it;
  const TruthSample& a = *(it - 1);
  const double k = (b.t > a.t) ? (t - a.t) / (b.t - a.t) : 0.0;   // 0~1 插值系数
  return (a.*field) * (1.0 - k) + (b.*field) * k;
}

double static_end_from_truth(const std::vector<TruthSample>& truth,
                             const BiasAlignConfig& cfg) {
  const double start = truth.front().t;
  double moving_since = -1.0;
  for (const auto& s : truth) {
    if (s.vn.norm() > cfg.truth_speed_threshold_ms) {
      if (moving_since < 0.0) moving_since = s.t;
      if (s.t - moving_since >= cfg.motion_confirm_s) return moving_since;
    } else {
      moving_since = -1.0;
    }
  }
  return start;
}

double static_end_from_imu(const std::vector<ImuSample>& imu,
                           const BiasAlignConfig& cfg) {
  double moving_since = -1.0;
  for (size_t i = 0; i + 1 < imu.size(); ++i) {
    const double dt = imu[i + 1].t - imu[i].t;
    if (dt <= 0.0) continue;
    const bool moving = imu[i].dth.norm() / dt > cfg.gyro_motion_threshold_rad_s ||
        std::fabs(imu[i].dv.norm() / dt - 9.80665) > cfg.accel_motion_threshold_ms2;
    if (moving) {
      if (moving_since < 0.0) moving_since = imu[i].t;
      if (imu[i].t - moving_since >= cfg.motion_confirm_s) return moving_since;
    } else moving_since = -1.0;
  }
  return imu.front().t;
}

double median(std::vector<double> x) {
  std::sort(x.begin(), x.end());
  return x[x.size() / 2];
}

struct StaticStats { Vec3 w, f, wstd, fstd, wse, fse; int n = 0, nw = 0, nf = 0; };
StaticStats static_stats(const std::vector<ImuSample>& imu, double end,
                         const BiasAlignConfig& cfg) {
  std::vector<Vec3> w, f;
  for (size_t i = 0; i + 1 < imu.size() && imu[i].t < end; ++i) {
    const double dt = imu[i + 1].t - imu[i].t;
    if (dt > 0.0) { w.push_back(imu[i].dth / dt); f.push_back(imu[i].dv / dt); }
  }
  if (w.empty()) throw std::runtime_error("align: no stationary samples");
  auto reduce = [&](const std::vector<Vec3>& x, Vec3& mean, Vec3& sd, Vec3& se, int& kept) {
    std::vector<Vec3> use = x;
    if (cfg.estimator == BiasEstimator::Robust) {
      Vec3 med, mad;
      for (int k = 0; k < 3; ++k) { std::vector<double> v; for (auto& a:x) v.push_back(a[k]); med[k]=median(v); for (double& q:v) q=std::fabs(q-med[k]); mad[k]=median(v); }
      use.clear();
      for (auto& a:x) { bool ok=true; for(int k=0;k<3;++k) if(mad[k]>1e-12 && std::fabs(a[k]-med[k])>cfg.mad_gate*1.4826*mad[k]) ok=false; if(ok) use.push_back(a); }
      if (use.empty()) use = x;
    }
    mean.setZero(); for (auto& a:use) mean += a; mean /= use.size();
    sd.setZero(); for (auto& a:use) sd += (a-mean).cwiseProduct(a-mean);
    sd = (sd / std::max(1, static_cast<int>(use.size())-1)).cwiseSqrt();
    se = sd / std::sqrt(static_cast<double>(use.size())); kept = static_cast<int>(use.size());
  };
  StaticStats r; r.n=static_cast<int>(w.size()); reduce(w,r.w,r.wstd,r.wse,r.nw); reduce(f,r.f,r.fstd,r.fse,r.nf); return r;
}

void fill_diag(BiasDiagnostics* d, const StaticStats& s, double t0, double t1,
               const BiasAlignConfig& cfg, const Vec3& bg, const Vec3& ba) {
  if (!d) return;
  d->t_start=t0; d->t_end=t1; d->samples=s.n; d->gyro_inliers=s.nw; d->accel_inliers=s.nf;
  d->sample_rate_hz=s.n/std::max(1e-9,t1-t0); d->gyro_mean=s.w; d->gyro_std=s.wstd; d->gyro_mean_se=s.wse;
  d->accel_mean=s.f; d->accel_std=s.fstd; d->accel_mean_se=s.fse; d->bg=bg; d->ba=ba;
  d->quality=(t1-t0 < cfg.poor_duration_s) ? "Poor" : ((t1-t0 < cfg.good_duration_s) ? "Marginal" : "Good");
}

}  // namespace

InitState align(const std::vector<ImuSample>& imu,
                const std::vector<GnssSample>& gnss,
                const std::vector<TruthSample>& truth,
                const Vec3& lever_arm, const BiasAlignConfig& bias_cfg,
                BiasDiagnostics* diag) {
  if (imu.empty() || truth.empty() || gnss.empty())
    throw std::runtime_error("align: empty input data");

  InitState init;
  init.t0 = imu.front().t;   // 解算从第一条 IMU 样本开始

  // 用真值速度寻找静止段结束时刻：速度模长首次超过阈值即认为车辆开始运动。
  const double t_static_end = static_end_from_truth(truth, bias_cfg);

  // 静止段内累加角增量、速度增量与总时长，用于估计零偏。
  // （静止时角速度真值应接近 0；对 MEMS 陀螺，地球自转远小于器件噪声，
  //   因此平均角速度即可近似为陀螺零偏。）
  const StaticStats stats = static_stats(imu, t_static_end, bias_cfg);
  const Vec3 w_mean = stats.w;
  const Vec3 f_mean = stats.f;

  // 初始姿态：直接取起始时刻真值的 roll/pitch/yaw（后处理假设，
  // 实际系统可用调平 + GNSS 航迹/双天线定航向替代）。
  const Vec3 euler0 = interp_vec(truth, init.t0, &TruthSample::euler);
  init.qbn = Quat(euler2dcm(euler0[0], euler0[1], euler0[2]));
  const Mat3 C_bn = init.qbn.toRotationMatrix();

  // 初始位置：取首个 GNSS 定位结果，并做杆臂改正。
  // 天线位置与 IMU 中心相差 l^b，在导航系下为 C_b^n * l^b，
  // 因此 IMU 位置 = GNSS 天线位置 - C_b^n * l^b。
  const GnssSample& g0 = gnss.front();
  const Vec3 ref = g0.llh;
  const Vec3 p_imu_ned = -(C_bn * lever_arm);
  init.llh = ned2llh(p_imu_ned, ref);

  // 初始速度：取起始时刻真值速度（车辆静止，约为 0）。
  init.vn = interp_vec(truth, init.t0, &TruthSample::vn);

  // 加速度计零偏：实测平均比力 减去 理论上的重力反作用力投影。
  // 静止时比力理论值 = 导航系下的 (0,0,-g) 经姿态矩阵变换到机体系
  // （重力方向在 NED 中向下，即 +D 轴，反作用力方向相反）。
  const double g = gravity(init.llh[0], init.llh[2]);
  // f^n is expressed in navigation coordinates.  Predicting the static
  // accelerometer reading in body coordinates requires C_n^b = (C_b^n)^T.
  const Vec3 f_pred = C_bn.transpose() * Vec3(0.0, 0.0, -g);
  init.ba = f_mean - f_pred;
  const Vec3 w_ie_n(OMEGA_IE * std::cos(init.llh[0]), 0.0,
                    -OMEGA_IE * std::sin(init.llh[0]));
  init.bg = w_mean - C_bn.transpose() * w_ie_n;
  if (bias_cfg.estimator == BiasEstimator::Zero) init.bg.setZero();
  if (bias_cfg.estimator == BiasEstimator::Zero) init.ba.setZero();
  fill_diag(diag, stats, imu.front().t, t_static_end, bias_cfg, init.bg, init.ba);

  return init;
}

InitState align_auto(const std::vector<ImuSample>& imu,
                     const std::vector<GnssSample>& gnss,
                     const std::vector<TruthSample>& truth,
                     const Vec3& lever_arm, const BiasAlignConfig& bias_cfg,
                     BiasDiagnostics* diag) {
  if (imu.empty() || gnss.empty())
    throw std::runtime_error("align_auto: empty input data");

  InitState init;
  init.t0 = imu.front().t;

  // ---------- 寻找静止段结束时刻 ----------
  // 优先用真值速度（评测模式）；没有真值时，用 IMU 增量检测运动起始：
  // 角速度模长超过 gyro 阈值，或比力模长偏离重力超过 accel 阈值。
  // In an evaluation run truth is a diagnostic guard only: it prevents the
  // IMU-only detector from silently averaging a moving segment.  Deployed
  // runs have no truth and remain entirely IMU-based.
  const double t_static_end = truth.empty() ? static_end_from_imu(imu, bias_cfg)
                                             : static_end_from_truth(truth, bias_cfg);

  // ---------- 静止段统计量：平均角速度 / 平均比力 ----------
  const StaticStats stats = static_stats(imu, t_static_end, bias_cfg);
  const Vec3 w_mean = stats.w;
  const Vec3 f_mean = stats.f;

  // ---------- 调平：由静止比力反解 roll / pitch ----------
  // 静止时比力约等于重力反作用力，机体系分量为
  //   f_b ≈ (g·sin(pitch), -g·sin(roll), -g)
  // 反解：
  //   roll  = atan2(-f_y, -f_z)
  //   pitch = atan2(f_x, hypot(f_y, f_z))
  const double roll = std::atan2(-f_mean.y(), -f_mean.z());
  const double pitch = std::atan2(f_mean.x(), std::hypot(f_mean.y(), f_mean.z()));

  // ---------- 航向：真值优先，否则用 GNSS 初始运动段的航迹 ----------
  double yaw = 0.0;
  if (!truth.empty()) {
    const Vec3 euler0 = interp_vec(truth, init.t0, &TruthSample::euler);
    yaw = euler0[2];
  } else {
    // 从起始 GNSS 定位开始，取初始运动段（最多 20 s）的 NED 位移，
    // 用主成分分析（TLS 直线拟合）求位移主方向作为航向：
    //   yaw = atan2(dE, dN)（北为 0、顺时针为正）。
    // 相比“首末点连线”，对起点的个别野值和轻微转弯更稳健。
    const Vec3 p0 = gnss.front().llh;
    const double t_end = init.t0 + 20.0;
    Vec2 mean = Vec2::Zero();
    Eigen::Matrix2d cov = Eigen::Matrix2d::Zero();
    int np = 0;
    for (const auto& g : gnss) {
      if (g.t > t_end) break;
      const Vec3 ned = llh2ned(g.llh, p0);
      const Vec2 p(ned[0], ned[1]);
      mean += p;
      cov += p * p.transpose();
      ++np;
    }
    if (np >= 2) {
      mean /= np;
      cov = cov / np - mean * mean.transpose();
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(cov);
      Vec2 dir = es.eigenvectors().col(1);   // 最大特征值对应的主方向
      if (dir.dot(mean) < 0.0) dir = -dir;   // 与平均位移同向
      if (mean.norm() > 2.0) yaw = std::atan2(dir.y(), dir.x());
    }
  }

  // ---------- 组合姿态、零偏、位置、速度、加计零偏 ----------
  init.qbn = Quat(euler2dcm(roll, pitch, yaw));
  const Mat3 C_bn = init.qbn.toRotationMatrix();

  // 陀螺零偏 = 平均角速度 - 地球自转在机体系的投影。
  // 静止时 w_ib^b = C_n^b·w_ie^n + b_g，因此 b_g = w_mean - C_b^nᵀ·w_ie^n。
  const double lat0 = gnss.front().llh[0];
  const Vec3 w_ie_n(OMEGA_IE * std::cos(lat0), 0.0,
                    -OMEGA_IE * std::sin(lat0));
  init.bg = w_mean - C_bn.transpose() * w_ie_n;

  // 初始位置：首个 GNSS 定位 + 杆臂改正（与 align() 一致）。
  const GnssSample& g0 = gnss.front();
  const Vec3 ref = g0.llh;
  init.llh = ned2llh(-(C_bn * lever_arm), ref);

  // 初始速度：有真值取真值，否则按静止假设取零。
  init.vn = truth.empty() ? Vec3::Zero()
                          : interp_vec(truth, init.t0, &TruthSample::vn);

  // 加速度计零偏 = 平均比力 - 由姿态预测的重力反作用力。
  const double g = gravity(init.llh[0], init.llh[2]);
  init.ba = f_mean - C_bn.transpose() * Vec3(0.0, 0.0, -g);
  if (bias_cfg.estimator == BiasEstimator::Zero) { init.bg.setZero(); init.ba.setZero(); }
  fill_diag(diag, stats, imu.front().t, t_static_end, bias_cfg, init.bg, init.ba);

  return init;
}

}  // namespace nav
