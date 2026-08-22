#pragma once
// align.hpp —— 静止段初始对准接口。
// 在捷联解算开始前，利用静止段数据与真值（后处理模式）估计出
// 初始位置、速度、姿态以及陀螺/加速度计零偏，作为 INS 解算的起点。

#include "data_io.hpp"

#include <vector>

namespace nav {

enum class BiasEstimator { Mean, Robust, Zero };

struct BiasAlignConfig {
  BiasEstimator estimator = BiasEstimator::Robust;
  double truth_speed_threshold_ms = 0.05;
  double gyro_motion_threshold_rad_s = 0.02;
  double accel_motion_threshold_ms2 = 0.5;
  double motion_confirm_s = 0.25;
  double mad_gate = 3.5;
  double poor_duration_s = 2.0;
  double good_duration_s = 10.0;
};

struct BiasDiagnostics {
  double t_start = 0.0, t_end = 0.0, sample_rate_hz = 0.0;
  int samples = 0, gyro_inliers = 0, accel_inliers = 0;
  Vec3 gyro_mean = Vec3::Zero(), gyro_std = Vec3::Zero();
  Vec3 accel_mean = Vec3::Zero(), accel_std = Vec3::Zero();
  Vec3 gyro_mean_se = Vec3::Zero(), accel_mean_se = Vec3::Zero();
  Vec3 bg = Vec3::Zero(), ba = Vec3::Zero();
  const char* quality = "Poor";
};

// 初始对准结果：捷联解算器 Ins 的输入。
struct InitState {
  Vec3 llh = Vec3::Zero();          // 初始位置（IMU 中心，纬度/经度 rad、高度 m）
  Vec3 vn = Vec3::Zero();           // 初始速度（NED，m/s）
  Quat qbn = Quat::Identity();      // 初始姿态四元数 q_b^n
  Vec3 bg = Vec3::Zero();           // 陀螺零偏 (rad/s)
  Vec3 ba = Vec3::Zero();           // 加速度计零偏 (m/s^2)
  double t0 = 0.0;                  // 初始时刻 (s)
};

// 静止粗对准（后处理模式，依赖真值），各分量的估计方式：
//  - 位置：取首个 GNSS 定位结果，并把天线相对 IMU 的杆臂改正到 IMU 中心；
//  - 速度：取起始时刻的真值速度（车辆静止，约为 0）；
//  - 姿态：直接取起始时刻真值的 roll/pitch/yaw；
//  - 陀螺零偏：静止段角增量之和除以总时长（即平均角速度）；
//  - 加速度计零偏：静止段平均比力 减去 由初始姿态预测的重力反作用力。
//
// 参数说明：
//   imu/gnss/truth —— 同一时段内按时间排序的三组样本序列；
//   lever_arm      —— GNSS 天线相对 IMU 的杆臂（机体系 b 下表示，单位 m）；
//   static_speed_thr —— 判断静止结束的速度阈值 (m/s)：
//                      真值速度模长一旦超过该值即认为车辆开始运动。
InitState align(const std::vector<ImuSample>& imu,
                const std::vector<GnssSample>& gnss,
                const std::vector<TruthSample>& truth,
                const Vec3& lever_arm, const BiasAlignConfig& bias_cfg = {},
                BiasDiagnostics* diag = nullptr);

// 自主粗对准（不依赖真值，适合实际系统 / 在线运行），各分量的估计方式：
//  - 静止段：用 IMU 自身的角增量/比力检测运动起始（truth 为空时）；
//    有真值时仍用真值速度更精确地找静止段（评测模式）；
//  - roll/pitch：静止段平均比力做“调平”反解；
//  - yaw：有真值用真值航向，否则用 GNSS 初始运动段位移方向（GNSS 航迹）；
//  - 陀螺零偏：静止段平均角速度，并扣除地球自转在机体系的投影；
//  - 加速度计零偏：平均比力 减去 由调平姿态预测的重力反作用力；
//  - 位置：首个 GNSS 定位 + 杆臂改正；速度：真值或零（静止假设）。
InitState align_auto(const std::vector<ImuSample>& imu,
                     const std::vector<GnssSample>& gnss,
                     const std::vector<TruthSample>& truth,
                     const Vec3& lever_arm, const BiasAlignConfig& bias_cfg = {},
                     BiasDiagnostics* diag = nullptr);

}  // namespace nav
