#pragma once
// calib.hpp —— IMU 标定误差模型（纯头文件，inline 实现）。
// 把惯性器件的主要确定性误差建模为：
//   x_true = (I + S + M) * x_meas
// 其中 S = diag(sx, sy, sz) 为标度因数误差矩阵（无量纲），
// M = [m]x 为交叉耦合（非正交安装误差角 m 的反对称矩阵）。
// 交叉耦合角与标度因数通常为 1e-4 ~ 1e-3 量级的小量。

#include "geo.hpp"

namespace nav {

// 一套 IMU 的标定参数：陀螺与加速度计各 3 个标度因数 + 3 个交叉耦合角。
// 全为零时模型退化为恒等变换（与未标定行为完全一致）。
struct ImuCalib {
  Vec3 sg = Vec3::Zero();  // 陀螺标度因数误差（无量纲，例如 5e-4 = 500 ppm）
  Vec3 mg = Vec3::Zero();  // 陀螺交叉耦合/非正交角 (rad)
  Vec3 sa = Vec3::Zero();  // 加速度计标度因数误差（无量纲）
  Vec3 ma = Vec3::Zero();  // 加速度计交叉耦合/非正交角 (rad)
};

// 构造补偿矩阵 T = I + S + M。
inline Mat3 calibration_matrix(const Vec3& s, const Vec3& m) {
  Mat3 S;
  S << s.x(), 0.0, 0.0,
       0.0, s.y(), 0.0,
       0.0, 0.0, s.z();
  return Mat3::Identity() + S + skew(m);
}

// 对陀螺角度增量做标度因数 + 交叉耦合补偿。
inline Vec3 compensate_gyro(const Vec3& dth, const ImuCalib& c) {
  return calibration_matrix(c.sg, c.mg) * dth;
}

// 对加速度计速度增量做标度因数 + 交叉耦合补偿。
inline Vec3 compensate_accel(const Vec3& dv, const ImuCalib& c) {
  return calibration_matrix(c.sa, c.ma) * dv;
}

}  // namespace nav
