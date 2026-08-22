#include "ins.hpp"

namespace nav {

// ---------------------------------------------------------------------------
// 单步机械编排：把本采样周期内的 IMU 增量积分到导航状态上。
// 流程（均在 NED 导航系下）：
//   1) 增量换算成角速度/比力，并扣除估计出的零偏；
//   2) 计算地球自转角速率 w_ie^n 与载体运动引起的导航系转动 w_en^n；
//   3) 用旋转矢量更新姿态四元数（姿态更新）；
//   4) 用比力方程更新 NED 速度（速度更新）；
//   5) 用速度与曲率半径更新大地坐标（位置更新）。
// ---------------------------------------------------------------------------
void Ins::step(const ImuSample& s) {
  dt_ = s.t - st_.t;
  if (dt_ <= 0.0) return;   // 时间没有前进（重复/乱序样本），直接跳过

  // 1) 标定补偿：先施加标度因数 + 交叉耦合修正（x_true = (I+S+M)·x_meas）。
  const Vec3 dth_c = compensate_gyro(s.dth, calib_);
  const Vec3 dv_c = compensate_accel(s.dv, calib_);

  // 2) 圆锥/划桨补偿（两子样算法，利用上一周期的增量）：
  //    旋转矢量 φ = dth + 1/12·(dth_prev × dth)
  //    速度增量 Δv = dv + 1/2·(dth × dv)
  //                     + 1/12·(dth_prev × dv + dv_prev × dth)
  // 载体做高频角振动/线振动时，可抑制圆锥误差与划桨误差。
  Vec3 rot = dth_c;
  Vec3 dvel = dv_c;
  if (has_prev_) {
    rot += (1.0 / 12.0) * prev_dth_.cross(dth_c);
    dvel += 0.5 * dth_c.cross(dv_c) +
            (1.0 / 12.0) * (prev_dth_.cross(dv_c) + prev_dv_.cross(dth_c));
  }
  prev_dth_ = dth_c;
  prev_dv_ = dv_c;
  has_prev_ = true;

  // 3) 增量 -> 平均比力，扣除加速度计零偏：
  //   f_ib^b = Δv/dt - ba  （机体系比力）
  const Vec3 f_b = dvel / dt_ - st_.ba;

  const double lat = st_.llh[0];
  const double h = st_.llh[2];
  double rm, rn;
  radii(lat, rm, rn);   // 当前位置的子午圈曲率半径 Rm、卯酉圈曲率半径 Rn

  // 地球自转角速率在 n 系的分量：
  //   w_ie^n = [Omega_e*cos(lat), 0, -Omega_e*sin(lat)]
  const Vec3 w_ie_n(OMEGA_IE * std::cos(lat), 0.0, -OMEGA_IE * std::sin(lat));
  // 载体相对地球运动引起的导航系转动角速率（运输速率）：
  //   w_en^n = [vE/(Rn+h), -vN/(Rm+h), -vE*tan(lat)/(Rn+h)]
  w_en_n_ = Vec3(st_.vn[1] / (rn + h), -st_.vn[0] / (rm + h),
                 -st_.vn[1] * std::tan(lat) / (rn + h));
  // n 系相对惯性系的角速率 = 地球自转 + 导航系转动
  w_in_n_ = w_ie_n + w_en_n_;

  C_bn_ = st_.qbn.toRotationMatrix();

  // ------------------------------ 姿态更新 ------------------------------
  // 本周期相对导航系的旋转矢量（含圆锥补偿项）：
  //   φ_nb^b = φ - (bg + C_n^b·w_in^n)·dt
  // 其中 bg 为估计的陀螺零偏，w_in^n 为导航系相对惯性系的角速率。
  const Vec3 rot_nb =
      rot - (st_.bg + C_bn_.transpose() * w_in_n_) * dt_;
  const double ang = rot_nb.norm();
  Quat dq = Quat::Identity();
  if (ang > 1e-12) {
    const Vec3 axis = rot_nb / ang;
    dq = Quat(std::cos(ang * 0.5), axis.x() * std::sin(ang * 0.5),
              axis.y() * std::sin(ang * 0.5), axis.z() * std::sin(ang * 0.5));
  }
  // 四元数左乘更新并归一化：q_new = (q_old * dq) / |q_old * dq|
  st_.qbn = (st_.qbn * dq).normalized();
  C_bn_ = st_.qbn.toRotationMatrix();

  // ------------------------------ 速度更新 ------------------------------
  // 先把比力旋转到导航系，再按比力方程积分：
  //   dv^n/dt = f^n - (2*w_ie^n + w_en^n) x v^n + g^n
  // 其中交叉项为哥氏加速度与向心加速度的修正，g^n 为正常重力。
  f_n_ = C_bn_ * f_b;
  const Vec3 g_n(0.0, 0.0, gravity(lat, h));   // NED 的 D 轴指向地心，重力向下为正
  st_.vn += (f_n_ - (2.0 * w_ie_n + w_en_n_).cross(st_.vn) + g_n) * dt_;

  // ------------------------------ 位置更新 ------------------------------
  // 由速度换算大地坐标变化率：
  //   lat_dot = vN/(Rm+h)
  //   lon_dot = vE/((Rn+h)*cos(lat))
  //   h_dot   = -vD
  st_.llh[0] += st_.vn[0] / (rm + h) * dt_;
  st_.llh[1] += st_.vn[1] / ((rn + h) * std::cos(lat)) * dt_;
  st_.llh[2] -= st_.vn[2] * dt_;

  st_.t = s.t;   // 推进解算时刻
}

}  // namespace nav
