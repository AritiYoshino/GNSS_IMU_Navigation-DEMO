#pragma once
// data_io.hpp —— 数据输入输出的数据结构与读取函数声明。
// 负责把 i2NAV / KF-GINS 数据集中的 IMU 原始增量、GNSS 定位、真值文件
// 解析成内存中的样本序列，供初始对准、INS 解算与误差评估使用。

#include "geo.hpp"

#include <string>
#include <vector>

namespace nav {

// IMU 原始输出（增量形式）：上一采样周期内的
// 角度增量 (rad) 与速度增量 (m/s)，除以 dt 即得平均角速度/比力。
struct ImuSample {
  double t = 0.0;              // 采样时刻 (s)
  Vec3 dth = Vec3::Zero();     // 角度增量 (rad)
  Vec3 dv = Vec3::Zero();      // 速度增量 (m/s)
};

// GNSS 定位结果：位置及其标准差（标准差在 EKF 中用作测量噪声）。
struct GnssSample {
  double t = 0.0;              // 采样时刻 (s)
  Vec3 llh = Vec3::Zero();     // 纬度/经度 (rad)、高度 (m)
  Vec3 std = Vec3::Zero();     // N/E/D 三个方向的位置标准差 (m)
};

// 真值（参考轨迹）：来自后处理结果，作为误差评估的基准。
struct TruthSample {
  double t = 0.0;              // 采样时刻 (s)
  Vec3 llh = Vec3::Zero();     // 纬度/经度 (rad)、高度 (m)
  Vec3 vn = Vec3::Zero();      // NED 速度 (m/s)
  Vec3 euler = Vec3::Zero();   // roll/pitch/yaw (rad)
};

// 三个加载函数：把对应的文本文件解析成样本序列，文件打不开时抛异常。
std::vector<ImuSample> load_imu(const std::string& path);
std::vector<GnssSample> load_gnss(const std::string& path);
std::vector<TruthSample> load_truth(const std::string& path);

// AlgoT1-3 原始记录：IMU 为 deg/s、g 的 $ALGOIMU 语句；GGA 为 NMEA 定位。
std::vector<ImuSample> load_algo_imu(const std::string& path);
std::vector<GnssSample> load_gga(const std::string& path, double time_offset_s);
std::vector<TruthSample> gnss_reference(const std::vector<GnssSample>& gnss);

}  // namespace nav
