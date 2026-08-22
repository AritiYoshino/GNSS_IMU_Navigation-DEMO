#pragma once
// ekf.hpp —— 15 状态误差状态卡尔曼滤波器（ES-EKF）声明。
// 用于“松组合”GNSS/INS：INS 负责名义状态的机械编排递推，EKF 估计
// 名义状态上的小误差，再用 1 Hz 的 GNSS 位置（可选速度）观测量修正，
// 修正量经 feedback() 回馈给 INS 状态。所有角度量均为 rad，时间为 s。

#include "geo.hpp"

namespace nav {

// 单款 IMU 的噪声参数（数值来自数据集 README）。
struct EkfConfig {
  double arw_deg_sqrthr = 0.2;         // 陀螺角度随机游走 ARW (deg/√hr)
  double vrw_m_s_sqrthr = 0.2;         // 加速度计速度随机游走 VRW (m/s/√hr)
  double gyro_bias_std_deg_hr = 100.0; // 陀螺零偏先验标准差 (deg/hr)
  double accel_bias_std_mgal = 500.0;  // 加速度计零偏先验标准差 (mGal)
  double corr_time_hr = 1.0;           // 零偏相关时间（一阶高斯-马尔可夫模型）
};

// 15 状态误差状态卡尔曼滤波器。
// 状态向量布局（每项 3 维，共 15 维）：
//   x = [δp^n, δv^n, ψ, δb_g, δb_a]
//     δp^n / δv^n —— NED 位置 / 速度误差；
//     ψ           —— 姿态小误差角（见下方约定）；
//     δb_g / δb_a —— 陀螺 / 加速度计零偏误差。
// 姿态误差约定：
//   C_b^n_hat = (I - [ψ]x) * C_b^n_true
// 即“估计姿态矩阵 = 真值姿态矩阵左乘一个小旋转误差矩阵”。
class Ekf {
 public:
  Ekf() = default;   // 默认构造：供引擎先声明、init 后再赋值

  explicit Ekf(const EkfConfig& cfg);

  // 初始化状态与协方差：误差状态清零，P 置为按 pos/vel/att 标准差平方
  // 以及零偏先验方差排列的对角阵。reset 之后才允许 predict/update。
  void reset(const Vec3& pos_std, const Vec3& vel_std, const Vec3& att_std);

  // 时间更新（按 IMU 频率调用）：构造误差状态转移矩阵 F，截断级数离散化
  // 得到 Φ = I + F·dt + F²·dt²/2，再传播协方差 P = Φ·P·Φᵀ + Q。
  void predict(const Vec3& f_n, const Mat3& C_bn, const Vec3& w_in_n,
               const Vec3& w_en_n, double dt);

  // 量测更新结果：accepted 表示量测通过了新息门限并已用于修正。
  struct UpdateResult {
    bool accepted = false;   // 是否被门限接受
    double nis = 0.0;        // 归一化新息平方（马氏距离的平方）
    Vec3 innovation = Vec3::Zero();  // 位置新息 z_p
    bool scaled = false;     // 是否因新息过大而对 R 做了软降权
  };

  // 量测更新（按 GNSS 频率调用）：用 GNSS 位置（可选 GNSS 速度）做修正。
  // 采用“分量级软拒绝”策略（生产滤波器常用）：
  //   - 位置新息超过 gate_pos 但未超过 gate_pos*hard_factor：
  //     按 NIS/gate 比例放大 R_pos 后仍接受（降权）；
  //   - 位置新息超过硬门限：整帧量测视为野值，直接拒绝；
  //   - 速度同理：超软门限降权，超硬门限丢弃速度分量（退化为仅位置）。
  // 协方差用 Joseph 形式更新以保证数值对称正定。
  UpdateResult update(const Vec3& p_imu_ned, const Vec3& v_imu_ned,
                      const Mat3& C_bn, const Vec3& lever_arm,
                      const Vec3& p_gnss_ned, const Vec3& pos_std,
                      double gate_pos, double gate_vel, double hard_factor,
                      const Vec3* v_gnss_ned = nullptr,
                      double vel_std = 0.05);

  // 把估计出的误差回馈进导航状态（位置/速度/姿态/零偏），随后误差状态清零。
  void feedback(NavState& st, const Vec3& ref_llh);

 private:
  EkfConfig cfg_;
  bool ready_ = false;                       // 是否已完成 reset 初始化
  Eigen::Matrix<double, 15, 15> P_;          // 误差协方差矩阵
  Eigen::Matrix<double, 15, 1> x_;           // 误差状态向量

  double S_g_ = 0.0;   // 陀螺白噪声 PSD，(rad/s)²·s
  double S_a_ = 0.0;   // 加速度计白噪声 PSD，(m/s²)²·s
  double S_bg_ = 0.0;  // 陀螺零偏驱动噪声 PSD
  double S_ba_ = 0.0;  // 加速度计零偏驱动噪声 PSD
  double tau_g_ = 3600.0;          // 陀螺零偏相关时间 (s)
  double tau_a_ = 3600.0;          // 加速度计零偏相关时间 (s)
  double gyro_bias_std_ = 0.0;     // 陀螺零偏先验标准差 (rad/s)
  double accel_bias_std_ = 0.0;    // 加速度计零偏先验标准差 (m/s²)
};

}  // namespace nav
