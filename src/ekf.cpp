#include "ekf.hpp"

#include <algorithm>
#include <cmath>

namespace nav {

namespace {
// 15x15 / 15x1 矩阵类型别名，便于书写状态转移与协方差运算。
using Mat15 = Eigen::Matrix<double, 15, 15>;
using Vec15 = Eigen::Matrix<double, 15, 1>;
}  // namespace

Ekf::Ekf(const EkfConfig& cfg) : cfg_(cfg) {
  // 把数据集 README 中的噪声参数换算成连续时间功率谱密度（PSD）：
  //   ARW: deg/√hr -> rad/√s，白噪声 PSD 为 S = σ²；
  //   VRW: m/s/√hr -> m/s/√s，同理 S = σ²。
  const double arw_rad_per_sqrt_s = cfg.arw_deg_sqrthr * DEG2RAD / 60.0;
  S_g_ = arw_rad_per_sqrt_s * arw_rad_per_sqrt_s;

  const double vrw_m_per_s_per_sqrt_s = cfg.vrw_m_s_sqrthr / 60.0;
  S_a_ = vrw_m_per_s_per_sqrt_s * vrw_m_per_s_per_sqrt_s;

  // 零偏建模为一阶高斯-马尔可夫过程：ḃ = -b/τ + w。
  // 其稳态方差为 σ² 时，驱动噪声的 PSD 为 S = 2σ²/τ。
  tau_g_ = cfg.corr_time_hr * 3600.0;
  tau_a_ = cfg.corr_time_hr * 3600.0;
  gyro_bias_std_ = cfg.gyro_bias_std_deg_hr * DEG2RAD / 3600.0;
  accel_bias_std_ = cfg.accel_bias_std_mgal * 1e-5;  // mGal -> m/s²

  S_bg_ = 2.0 * gyro_bias_std_ * gyro_bias_std_ / tau_g_;
  S_ba_ = 2.0 * accel_bias_std_ * accel_bias_std_ / tau_a_;
}

void Ekf::reset(const Vec3& pos_std, const Vec3& vel_std, const Vec3& att_std) {
  // 误差状态清零：上一轮反馈后认为没有残余误差。
  x_.setZero();
  // 协方差置为对角阵，对角线按状态分块填入初始不确定度的平方：
  //   P = diag(pos_std², vel_std², att_std², σ_bg²·I, σ_ba²·I)
  P_.setZero();
  P_.block<3, 3>(0, 0) = pos_std.cwiseProduct(pos_std).asDiagonal();
  P_.block<3, 3>(3, 3) = vel_std.cwiseProduct(vel_std).asDiagonal();
  P_.block<3, 3>(6, 6) = att_std.cwiseProduct(att_std).asDiagonal();
  P_.block<3, 3>(9, 9) =
      Mat3::Identity() * gyro_bias_std_ * gyro_bias_std_;
  P_.block<3, 3>(12, 12) =
      Mat3::Identity() * accel_bias_std_ * accel_bias_std_;
  ready_ = true;
}

void Ekf::predict(const Vec3& f_n, const Mat3& C_bn, const Vec3& w_in_n,
                  const Vec3& w_en_n, double dt) {
  if (!ready_ || dt <= 0.0) return;

  // 地球自转角速率 = n 系相对惯性系角速率 - 导航系转动角速率。
  const Vec3 w_ie_n = w_in_n - w_en_n;

  // 连续时间误差状态转移矩阵 F（按 3x3 分块写出），对应动力学：
  //   δṗ   = -[w_en^n]x·δp + δv
  //   δv̇   = +[f^n]x·ψ - [(2w_ie^n + w_en^n)]x·δv + C_b^n·δb_a
  //   ψ̇    = -[w_in^n]x·ψ - C_b^n·δb_g
  //   δḃg  = -δb_g/τ_g
  //   δḃa  = -δb_a/τ_a
  // 注意 δv̇ 中姿态耦合项取正号，是因为姿态误差约定为
  // C_hat = (I - [ψ]x)·C_true（代入速度误差动力学后符号反转）。
  Mat15 F = Mat15::Zero();
  F.block<3, 3>(0, 0) = -skew(w_en_n);
  F.block<3, 3>(0, 3) = Mat3::Identity();
  F.block<3, 3>(3, 3) = -skew(2.0 * w_ie_n + w_en_n);
  F.block<3, 3>(3, 6) = skew(f_n);
  F.block<3, 3>(3, 12) = C_bn;
  F.block<3, 3>(6, 6) = -skew(w_in_n);
  F.block<3, 3>(6, 9) = -C_bn;
  F.block<3, 3>(9, 9) = -Mat3::Identity() / tau_g_;
  F.block<3, 3>(12, 12) = -Mat3::Identity() / tau_a_;

  // 状态转移矩阵的截断级数离散化：
  //   Φ = I + F·dt + F²·dt²/2
  // 对 IMU 采样周期（约 5 ms）而言，二阶截断精度已足够，且比矩阵指数开销小。
  const Mat15 Phi =
      Mat15::Identity() + F * dt + F * F * (dt * dt * 0.5);

  // 过程噪声协方差的一阶离散近似：Q ≈ G·Qc·Gᵀ·dt。
  // 这里把四个独立噪声源（加速度计/陀螺白噪声、两个零偏驱动噪声）的
  // PSD 直接乘 dt，填到对应状态分块上（输入阵 G 视为单位阵的近似）。
  Mat15 Q = Mat15::Zero();
  Q.block<3, 3>(3, 3) = Mat3::Identity() * (S_a_ * dt);    // 加速度计白噪声 -> δv
  Q.block<3, 3>(6, 6) = Mat3::Identity() * (S_g_ * dt);    // 陀螺白噪声 -> ψ
  Q.block<3, 3>(9, 9) = Mat3::Identity() * (S_bg_ * dt);   // 陀螺零偏游走
  Q.block<3, 3>(12, 12) = Mat3::Identity() * (S_ba_ * dt); // 加计零偏游走

  // 协方差时间传播：P = Φ·P·Φᵀ + Q
  P_ = Phi * P_ * Phi.transpose() + Q;
}

Ekf::UpdateResult Ekf::update(const Vec3& p_imu_ned, const Vec3& v_imu_ned,
                              const Mat3& C_bn, const Vec3& lever_arm,
                              const Vec3& p_gnss_ned, const Vec3& pos_std,
                              double gate_pos, double gate_vel,
                              double hard_factor, const Vec3* v_gnss_ned,
                              double vel_std) {
  if (!ready_) return {};

  bool has_vel = (v_gnss_ned != nullptr);

  // ---- 1) 位置新息预检 ----
  // 位置新息 z_p = 预测天线位置 - GNSS 实测位置，
  // 预测天线位置 = IMU 位置 + C_b^n·l^b（杆臂按当前姿态变换）。
  const Vec3 zp = p_imu_ned + C_bn * lever_arm - p_gnss_ned;
  // 位置新息协方差：S_pp = P_pp + R_pp。
  const Mat3 Rpp = pos_std.cwiseProduct(pos_std).asDiagonal();
  const Mat3 Spp = P_.block<3, 3>(0, 0) + Rpp;
  const double nis_pos = zp.transpose() * Spp.inverse() * zp;

  UpdateResult out;
  out.innovation = zp;
  out.nis = nis_pos;
  // 硬拒绝：位置新息超过“软门限 × hard_factor”或数值异常时，
  // 整帧量测视为野值，直接丢弃。
  if (!std::isfinite(nis_pos) || nis_pos > gate_pos * hard_factor) {
    out.accepted = false;
    return out;
  }
  // 软拒绝：新息超过软门限但未超硬门限时，按 NIS/gate 比例放大 R，
  // 等效于给本次量测降权（防止过度自信的 R 放大野值影响）。
  const double scale_pos = std::max(1.0, nis_pos / gate_pos);

  // ---- 2) 速度新息预检（可选量测，逻辑同上）----
  Vec3 zv = Vec3::Zero();
  double scale_vel = 1.0;
  if (has_vel) {
    zv = v_imu_ned - *v_gnss_ned;
    const Mat3 Rvv = Mat3::Identity() * (vel_std * vel_std);
    const Mat3 Svv = P_.block<3, 3>(3, 3) + Rvv;
    const double nis_vel = zv.transpose() * Svv.inverse() * zv;
    if (!std::isfinite(nis_vel) || nis_vel > gate_vel * hard_factor) {
      has_vel = false;   // 速度硬拒绝：退化为“仅位置”更新
    } else {
      scale_vel = std::max(1.0, nis_vel / gate_vel);
    }
  }

  // ---- 3) 组装 H / z / R ----
  // 量测矩阵：位置观测直接对应 δp，速度观测直接对应 δv；
  // 杆臂的姿态耦合项有意不写进 H（姿态主要通过速度量测观测）。
  Eigen::Matrix<double, 6, 15> H = Eigen::Matrix<double, 6, 15>::Zero();
  H.block<3, 3>(0, 0) = Mat3::Identity();
  Eigen::Matrix<double, 6, 1> z = Eigen::Matrix<double, 6, 1>::Zero();
  z.head<3>() = zp;
  Eigen::Matrix<double, 6, 6> R = Eigen::Matrix<double, 6, 6>::Zero();
  R.block<3, 3>(0, 0) = Rpp * scale_pos;
  if (has_vel) {
    H.block<3, 3>(3, 3) = Mat3::Identity();
    z.tail<3>() = zv;
    R.block<3, 3>(3, 3) =
        Mat3::Identity() * (vel_std * vel_std) * scale_vel;
  } else {
    // 无速度量测：把对应块设成极大值（等效忽略该项）。
    R.block<3, 3>(3, 3) = Mat3::Identity() * 1e6;
  }

  // ---- 4) 标准 EKF 量测更新 ----
  //   S = H·P·Hᵀ + R             新息协方差
  //   K = P·Hᵀ·S⁻¹              卡尔曼增益
  //   x = K·z                    误差状态修正
  //   P = (I-KH)P(I-KH)ᵀ + KRKᵀ  Joseph 协方差更新（数值更稳健）
  const Eigen::Matrix<double, 6, 6> S = H * P_ * H.transpose() + R;
  const Eigen::Matrix<double, 15, 6> K = P_ * H.transpose() * S.inverse();
  // 本流程每次量测后立刻 feedback()，两次量测之间 x_ 恒为零，
  // 因此这里直接用 K·z 覆盖 x_（而非累加）。
  x_ = K * z;
  const Mat15 IKH = Mat15::Identity() - K * H;
  P_ = IKH * P_ * IKH.transpose() + K * R * K.transpose();
  out.accepted = true;
  out.scaled = (scale_pos > 1.0) || (scale_vel > 1.0);
  return out;
}

void Ekf::feedback(NavState& st, const Vec3& ref_llh) {
  if (!ready_) return;

  // 取出 15 维误差状态的分块。
  const Vec3 dp = x_.segment<3>(0);   // 位置误差
  const Vec3 dv = x_.segment<3>(3);   // 速度误差
  const Vec3 psi = x_.segment<3>(6);  // 姿态误差角
  const Vec3 dbg = x_.segment<3>(9);  // 陀螺零偏误差
  const Vec3 dba = x_.segment<3>(12); // 加速度计零偏误差

  // 位置反馈：把当前估计转到当地 NED，减去 δp，再转回大地坐标。
  st.llh = ned2llh(llh2ned(st.llh, ref_llh) - dp, ref_llh);
  // 速度反馈：直接减去速度误差。
  st.vn -= dv;

  // 姿态反馈：由约定 C_hat = (I - [ψ]x)·C_true 解出
  //   C_true ≈ (I + [ψ]x)·C_hat
  // 即用一阶小角度矩阵修正当前姿态矩阵，再转回四元数并归一化。
  const Mat3 C = st.qbn.toRotationMatrix();
  st.qbn = Quat((Mat3::Identity() + skew(psi)) * C).normalized();

  // 零偏反馈：把零偏误差累加进名义零偏估计。
  st.bg += dbg;
  st.ba += dba;
  // 闭环反馈完成后，误差状态清零。
  x_.setZero();
}

}  // namespace nav
