#pragma once
// engine.hpp —— 在线流式组合导航引擎 GnssInsEngine。
// 把“读文件 -> 一次跑完”的离线流程解耦成逐帧接口 process_imu / process_gnss：
// 同一套算法既可用于离线回放，也可直接接入实时数据源（串口 / 网络 / ROS2）。
// 引擎内部负责：初始对准、IMU 机械编排 + EKF 时间更新、GNSS 量测缓冲与
// 延迟补偿、新息门限野值拒绝、GNSS 中断检测与滤波器重收敛。

#include "align.hpp"
#include "calib.hpp"
#include "ekf.hpp"
#include "ins.hpp"

#include <deque>

namespace nav {

// 引擎运行参数（故障检测 / 时间处理 / 对准模式）。
struct EngineConfig {
  ImuCalib calib;                   // IMU 标定参数
  bool use_truth_align = false;     // true：用真值姿态对准（评测模式）
  bool evaluation_truth_init = false; // truth used once at initialization only
  bool enable_gnss = true;          // false：纯惯导（不做量测更新）
  // Minimum interval between two GNSS measurement updates.  The source data
  // remains untouched; samples that arrive before this interval elapses are
  // deliberately not supplied to the EKF.  0 uses every source sample.
  double gnss_update_interval_s = 1.0;
  double gnss_latency_s = 0.0;      // GNSS 量测延迟 (s)，>0 时启用延迟补偿
  double vel_std_ms = 0.05;         // GNSS 差分速度量测噪声 (m/s)
  bool use_gnss_vel = true;         // 是否使用 GNSS 差分速度量测
  double gate_nis_pos = 40.0;       // 位置新息软门限（宽松，兼顾厘米级精度）
  double gate_nis_vel = 40.0;       // 速度新息软门限
  double gate_reject_factor = 4.0;  // 超过“软门限×该系数”才硬拒绝
  double min_pos_std_m = 0.02;      // GNSS 位置标准差下限（防 R=0 退化）
  int warmup_updates = 20;          // 初始收敛预热期：前 N 次量测免门限
  double max_outage_s = 60.0;       // GNSS 超过该间隔判定为中断
  int max_consecutive_reject = 3;   // 连续拒绝达到该次数后重初始化滤波器
  Vec3 init_pos_std{0.5, 0.5, 1.0}; // 初始位置标准差 (m)
  Vec3 init_vel_std{0.1, 0.1, 0.1}; // 初始速度标准差 (m/s)
  Vec3 init_att_std{0.1, 0.1, 0.2}; // 初始姿态标准差 (deg，内部转 rad)
  // Optional diagnostic override for a known, fixed sensor bias.  It is
  // deliberately opt-in so normal runs continue to use static alignment.
  bool use_initial_bias_override = false;
  Vec3 initial_bg = Vec3::Zero();  // rad/s
  Vec3 initial_ba = Vec3::Zero();  // m/s²
  BiasAlignConfig bias_align;
};

// 引擎状态：正常 / GNSS 中断 / 未初始化。
enum class EngineStatus {
  Uninitialized,
  Running,
  GnssOutage,
};

// 运行统计（用于诊断与日志）。
struct EngineStats {
  int imu_count = 0;                 // 处理的 IMU 帧数
  int gnss_processed = 0;            // 被消费的 GNSS 量测数
  int gnss_skipped = 0;              // 因融合间隔而跳过的源 GNSS 量测数
  int updates = 0;                   // 到达滤波器的量测数
  int accepted = 0;                  // 通过门限并被使用的量测数
  int soft_scaled = 0;               // 因新息偏大而降权接受的量测数
  int rejected = 0;                  // 被门限拒绝的野值数
  int reinit_count = 0;              // 滤波器重初始化次数
  double last_gnss_age_s = 0.0;      // 距最近一次 GNSS 量测的时间 (s)
};

class GnssInsEngine {
 public:
  GnssInsEngine(const EkfConfig& ekf_cfg, const EngineConfig& cfg);

  // 载入初始对准所需数据：完成对准、构造 INS、重置 EKF，并把全部 GNSS
  // 量测压入待处理队列（离线回放模式）。在线模式下也可只传少量数据，
  // 后续 GNSS 用 process_gnss() 逐个送入。
  void init(const std::vector<ImuSample>& imu,
            const std::vector<GnssSample>& gnss,
            const std::vector<TruthSample>& truth,
            const Vec3& lever_arm);

  // 处理一帧 IMU 增量：机械编排 + EKF 时间更新，并按时间消费到期的
  // GNSS 量测（含延迟补偿）。返回 true 表示到达 1 Hz 整秒输出时刻。
  bool process_imu(const ImuSample& s);

  // 送入一帧 GNSS 定位：入队，待 IMU 时间越过 g.t + latency 后消费；
  // 延迟补偿用 t_fix = g.t 时刻的历史快照计算新息。
  void process_gnss(const GnssSample& g);

  const NavState& state() const { return ins_.state(); }
  EngineStatus status() const { return status_; }
  const EngineStats& stats() const { return stats_; }
  const Vec3& ref_llh() const { return ref_llh_; }
  const BiasDiagnostics& bias_diagnostics() const { return bias_diagnostics_; }

 private:
  // 延迟补偿用的状态快照：在 1 Hz 输出时刻保存一次。
  struct Snapshot {
    double t = 0.0;
    Vec3 llh = Vec3::Zero();
    Vec3 vn = Vec3::Zero();
    Mat3 C_bn = Mat3::Identity();
  };

  void apply_gnss(const GnssSample& g,
                  const GnssSample* next);  // 消费一帧到期的 GNSS 量测
  void enqueue_gnss_if_due(const GnssSample& g);
  void snapshot();                        // 保存当前状态快照
  const Snapshot* find_snapshot(double t) const;  // 查找 t 时刻最近的快照

  EkfConfig ekf_cfg_;
  EngineConfig cfg_;
  Ins ins_;                 // 机械编排器（名义状态）
  Ekf ekf_;                 // 误差状态滤波器
  Vec3 ref_llh_ = Vec3::Zero();   // NED 转换参考点（首个 GNSS 定位）
  Vec3 lever_arm_ = Vec3::Zero(); // 天线-IMU 杆臂
  std::deque<GnssSample> gnss_queue_;  // 待消费的 GNSS 量测
  std::deque<Snapshot> snapshots_;     // 延迟补偿用的历史快照

  EngineStatus status_ = EngineStatus::Uninitialized;
  EngineStats stats_;
  double t_last_gnss_ = -1e9;   // 最近一次被消费的 GNSS 时刻
  double t_last_scheduled_gnss_ = -1e9;  // 最近一次送入 EKF 队列的时刻
  int consecutive_reject_ = 0;  // 连续被门限拒绝的次数
  double next_out_ = 0.0;       // 下一个 1 Hz 输出时刻
  bool out_ready_ = false;
  BiasDiagnostics bias_diagnostics_;
};

}  // namespace nav
