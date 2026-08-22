#pragma once
// ins.hpp —— 捷联惯导机械编排（INS mechanization）类声明。
// 作用：在本地 NED（北-东-地）导航系下，把 IMU 输出的角增量/速度增量
//       逐采样周期递推积分，得到位置、速度、姿态；纯惯导和 EKF 组合导航
//       都用它作为“名义状态”的传播器。

#include "align.hpp"
#include "calib.hpp"
#include "data_io.hpp"
#include "geo.hpp"

namespace nav {

class Ins {
 public:
  Ins() = default;   // 默认构造：供引擎先声明、init 后再赋值

  // 用初始对准（align）给出的 InitState 构造解算器：
  // 把初始时刻/位置/速度/姿态/零偏写入状态，并同步求出初始姿态矩阵 C_b^n。
  // 构造时可选地传入 IMU 标定参数（标度因数/交叉耦合），
  // 在增量补偿阶段先标定、后扣零偏。
  explicit Ins(const InitState& init, const ImuCalib& calib = {})
      : st_{init.t0, init.llh, init.vn, init.qbn, init.bg, init.ba},
        C_bn_{init.qbn.toRotationMatrix()},
        calib_{calib} {}

  // 核心入口：对一个 IMU 采样间隔（s.t 与上一个样本之间）做一次机械编排，
  // 依次完成姿态更新 -> 速度更新 -> 位置更新，详见 ins.cpp。
  void step(const ImuSample& s);

  // 当前导航状态的读写接口。
  NavState& state() { return st_; }
  const NavState& state() const { return st_; }

  // 以下四个量来自最近一次 step()，供 EKF 的一步预测（predict）使用：
  double last_dt() const { return dt_; }          // 上一步的时间间隔 (s)
  const Vec3& last_f_n() const { return f_n_; }     // 导航系比力 f^n
  const Mat3& last_C_bn() const { return C_bn_; }   // 姿态矩阵 C_b^n
  const Vec3& last_w_in_n() const { return w_in_n_; } // w_in^n：n 系相对惯性系角速率
  const Vec3& last_w_en_n() const { return w_en_n_; } // w_en^n：n 系相对地球系角速率

 private:
  NavState st_;                            // 当前导航状态（位置/速度/姿态/零偏）
  double dt_ = 0.0;                        // 最近一个采样周期
  Vec3 f_n_ = Vec3::Zero();                // 最近一步旋转到导航系的比力
  Mat3 C_bn_ = Mat3::Identity();           // 最近一步的姿态矩阵 C_b^n
  Vec3 w_in_n_ = Vec3::Zero();             // n 系相对 i 系的角速率在 n 系的分量
  Vec3 w_en_n_ = Vec3::Zero();             // n 系相对 e 系的角速率（导航系转动）
  ImuCalib calib_;                         // IMU 标定参数
  Vec3 prev_dth_ = Vec3::Zero();           // 上一周期的角增量（圆锥补偿用）
  Vec3 prev_dv_ = Vec3::Zero();            // 上一周期的速度增量（划桨补偿用）
  bool has_prev_ = false;                  // 是否已有上一周期增量
};

}  // namespace nav
