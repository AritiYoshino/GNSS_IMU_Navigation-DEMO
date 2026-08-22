# 组合导航仿真平台（C++ / WebGIS）

基于武汉大学 i2Nav **Awesome GINS Dataset** 的入门级 GNSS/INS 组合导航仿真平台：
读入 4 款 MEMS IMU 的原始增量数据和 GNSS RTK 定位结果，跑通
「静态初始对准 → 捷联惯导机械编排 → 松组合卡尔曼滤波 → 真值误差评估 → 轨迹可视化」的完整闭环。

## 1. 目录结构

```text
Navigation/
├── CMakeLists.txt          # CMake 工程
├── build.bat               # 一键编译脚本（见第 3 节说明）
├── config/imus.json        # 四款 IMU 的杆臂与噪声参数
├── src/                    # C++ 解算核心
│   ├── geo.hpp             # 坐标系、重力、欧拉角约定
│   ├── calib.hpp           # IMU 标定误差模型（标度因数/交叉耦合）
│   ├── data_io.*           # .txt / .pos / .nav 读取
│   ├── align.*             # 静止/自主初始对准
│   ├── ins.*               # 捷联惯导机械编排（含圆锥/划桨补偿）
│   ├── ekf.*               # 15 状态误差状态卡尔曼滤波（含故障处理）
│   ├── engine.*            # 在线流式组合导航引擎
│   ├── experiment.*        # 单次实验编排与真值评估
│   ├── output.*            # CSV / JSON / GeoJSON 输出
│   └── main.cpp            # 命令行入口
├── web/index.html          # WebGIS 轨迹回放页面
├── results/                # 运行结果（自动生成）
└── data/                   # 数据集（见 data/数据使用说明.md）
```

## 2. 依赖

- CMake ≥ 3.16，GCC/MinGW（C++17）
- 头文件库（已放在 `third_party/`，无需安装）：
  - Eigen（`third_party/eigen`）
  - nlohmann/json（`third_party/nlohmann/json.hpp`）

## 3. 编译

本机 MSYS2 的 GCC 依赖 DLL 需要先放入 PATH（否则会被 Anaconda 的 mingw 库抢先加载，
导致 `cc1plus` 报 0xC0000139 静默失败）：

```bat
set PATH=C:\msys64\ucrt64\bin;%PATH%
cmake -S . -B build -G "MinGW Makefiles" -DCMAKE_CXX_COMPILER=C:/msys64/ucrt64/bin/g++.exe
cmake --build build -j 4
```

或直接运行 `build.bat`（内含上面的 PATH 修正）。若 PATH 中没有其他 mingw 环境，可忽略该修正。

## 4. 运行

```bat
set PATH=C:\msys64\ucrt64\bin;%PATH%
build\navsim.exe                     # 运行全部 8 组实验（4 IMU × 2 模式）
build\navsim.exe --imu i300 --mode ekf   # 只跑单个 IMU 的组合模式
build\navsim.exe --out results            # 自定义输出目录
```

模式：`ins` = 纯惯导（无 GNSS 辅助），`ekf` = 松组合（GNSS 位置 + 可选差分速度辅助）。默认每 1 s 融合一次；可设置为 2 s、3 s 或更长。

### 重庆山区 AlgoT1-3 数据

`ChongQingData` 已支持原始 `$ALGOIMU`（100 Hz，角速度/比力）和 NMEA GGA 定位：

```bat
build\navsim.exe --config config\chongqing_data.json --out results\chongqing_data --mode both
```

该数据未附后处理真值，结果中的 `reference=gnss` 表示位置/速度误差相对 GGA 定位参考；姿态误差不具备可验证基准，故汇总中为 `nan`。

配置文件 `config/*.json` 支持按 IMU 覆盖参数：

- `"align": "auto"`（默认，自主对准）或 `"truth"`（真值姿态对准，评测模式）；
- `"calib": {"sg": [...], "mg": [...], "sa": [...], "ma": [...]}`——陀螺/加计的
  标度因数与交叉耦合标定参数（默认全零）；
- 顶层 `"engine": {...}` 可配置新息门限、GNSS 延迟、中断判定时间、预热期等（见 6.5）。
- `"engine": {"gnss_update_interval_s": 3.0}` 表示每至少 3 s 才使用一次 GNSS 量测修正；不改写原始 GNSS 文件。命令行可用 `--gnss-interval 3` 临时覆盖，桌面端与 Web 运行面板也提供同一选项。

## 5. 输出文件（results/）

| 文件 | 内容 |
| --- | --- |
| `<IMU>_<mode>.csv` | 1 Hz 轨迹：时间、纬经高、NED 速度、roll/pitch/yaw |
| `<IMU>_<mode>_error.csv` | 1 Hz 误差：位置 NED、速度、姿态、水平/3D 位置误差 |
| `<IMU>_ins_result.txt` | 纯 INS 的空格分隔轨迹（无表头），可被 `numpy.loadtxt` 直读 |
| `summary.csv / summary.json` | 8 组实验的 RMSE 汇总 |
| `trajectories.geojson` | 真值 + 8 条解算轨迹，供 Web 地图加载 |

单 IMU 的纯 INS 运行还会产生便于诊断的 `ins_result.txt`：

```bat
build\navsim.exe --imu ADIS16460 --mode ins --out results\adis_ins
python -m pip install numpy matplotlib
python plot_ins_error.py results\adis_ins\ins_result.txt data\ADIS16460\ADIS16460\ADIS16460\truth.nav --save-dir results\adis_ins\plots
```

脚本会将 truth 的第 2 列 SOW 插值至 INS 时刻，输出 NED/速度/姿态/水平误差与重力泄漏估计的五张独立图，并打印末端诊断统计。

若要研究真值辅助下的常值 bias 性能上限（非实时算法），使用：

```bat
python -m pip install scipy numpy
python tools\optimize_oracle_bias.py --imu ADIS16460 --calibration-duration 60 --out out\oracle_adis
```

该工具仅在优化时读取 truth，产生一组固定 `bg/ba` 后对全程运行纯 INS；结果写入 `oracle_bias_result.json`、`oracle_calibrated_config.json` 及 `oracle_constant/`。

## 6. 算法说明

### 6.1 坐标系与姿态约定

- b 系 = 前-右-下（FRD），n 系 = 北-东-地（NED），位置采用 WGS-84。
- 姿态矩阵 `C_b^n = Ry(-pitch)·Rx(-roll)·Rz(yaw)`，yaw 为从北顺时针计的航向。
  该约定是用数据集静置段的实测比力 `f_b = (g·sin(pitch), -g·sin(roll), -g)` 验证得到的，
  与 README 中给出的 roll/pitch/yaw 直接对应。
- 提取公式：`roll = asin(C(1,2))`、`pitch = atan2(-C(0,2), C(2,2))`、`yaw = atan2(C(1,0), C(1,1))`。

### 6.2 初始对准（align.cpp）

车辆起始约 0.77 s 静止。默认使用**自主粗对准**（不依赖真值，可在线运行）：

- 静止段：优先用真值速度定位静止结束（评测模式），没有真值时用 IMU 角增量/比力自检测；
- roll/pitch：静置段平均比力“调平”反解；
- yaw：有真值用真值航向，否则对初始 20 s GNSS 运动段做主成分（TLS）直线拟合取航向；
- 陀螺零偏：静置段平均角速度扣除地球自转在机体系的投影；
- 加计零偏：平均比力减去由调平姿态预测的重力反作用力；
- 初始位置：首个 GNSS 定位 + 杆臂改正；初始速度：真值或零（静止假设）。

配置 `"align":"truth"` 可切回旧的真值姿态对准（评测模式，用于与基准结果对照）。

### 6.3 机械编排（ins.cpp，约 200 Hz）

增量转角速度/比力并扣除零偏 → 四元数姿态更新 → 比力旋转到 n 系、
扣除哥氏力、加重力 → NED 速度更新 → 经纬高更新。重力用 WGS-84 正常重力模型。
增量处理阶段包含：

- **标定补偿**：先施加标度因数 + 交叉耦合修正（`calib.hpp`，默认恒等变换）；
- **圆锥/划桨补偿**：两子样算法 `φ = dth + 1/12·(dth_prev×dth)`、
  `Δv = dv + 1/2·(dth×dv) + 1/12·(dth_prev×dv + dv_prev×dth)`，
  抑制高频角振动/线振动引起的圆锥误差与划桨误差。

### 6.4 松组合 EKF（ekf.cpp）

15 状态误差状态卡尔曼滤波，状态 = [位置误差, 速度误差, 姿态误差, 陀螺零偏, 加计零偏]：

- 预测：在 IMU 频率下传播误差协方差 P；
- 量测：1 Hz GNSS 位置（用 .pos 自带标准差作噪声），并叠加由相邻定位差分得到的
  GNSS 速度（噪声 0.05 m/s）——速度辅助对零偏估计和姿态收敛很关键；
- 反馈：闭环校正位置、速度、姿态和零偏，然后清零误差状态。

工程化防护（见 6.5）：

- 位置/速度“分量级软拒绝”：新息超过软门限时按 NIS/gate 比例放大 R 降权，
  超过“软门限 × gate_reject_factor”才硬拒绝；预热期（前 warmup_updates 次量测）免门限；
- 协方差用 Joseph 形式更新，避免数值不对称/非正定；GNSS 位置噪声设下限防 P 过早收敛。

### 6.5 在线流式引擎与故障/时间处理（engine.*）

`GnssInsEngine` 把算法解耦为逐帧接口 `process_imu() / process_gnss()`，
离线实验只是它的一个驱动（experiment.cpp），同一套算法可直接接串口/网络/ROS2：

- **实时接口**：每帧 IMU 只做一次机械编排 + 一次 EKF 时间更新，无批量依赖；
- **故障处理**：新息软/硬门限野值拒绝、连续拒绝自动重初始化、
  GNSS 中断状态（`max_outage_s`，期间只传播不更新）；
- **时间处理**：GNSS 延迟补偿（`gnss_latency_s`，用历史状态快照计算新息）、
  1 Hz 整秒输出与时间戳保持；
- **诊断**：每次运行打印 updates / accepted / soft / rejected / reinit 统计。

引擎参数在配置文件的顶层 `"engine"` 对象中设置，包括
`gate_nis_pos`、`gate_nis_vel`、`gate_reject_factor`、`warmup_updates`、
`max_outage_s`、`gnss_latency_s`、`gnss_update_interval_s`、`min_pos_std_m`、`vel_std_ms` 等。

GNSS 文件并不要求一定是 1 Hz：读取器按每条记录的时间戳工作。普通定位文件每行至少为 `t lat_deg lon_deg h_m stdN stdE stdU`；重庆数据使用 NMEA GGA（通过 `"gnss_format": "gga"` 指定）。`gnss_update_interval_s` 是“最小融合间隔”，因此源文件是 1 Hz 时设为 3 会使用约每三条中的一条，源文件是 5 Hz 时同样会降至约每 3 s 一次；设为 `0` 则融合每一条源记录。

## 7. 验证结果（全时长 1617 s）

| IMU | 纯惯导水平漂移 RMS | 组合水平 RMS | 组合 3D RMS | 组合速度 RMS | 组合航向 RMS |
| --- | --- | --- | --- | --- | --- |
| ICM20602（消费级） | 1047 km | 0.044 m | 0.075 m | 0.037 m/s | 0.74° |
| ADIS16460（工业级） | 564 km | 0.153 m | 0.159 m | 0.075 m/s | 0.79° |
| ADIS16465（工业级） | 511 km | 0.037 m | 0.044 m | 0.028 m/s | 0.67° |
| HGuide-i300（工业级） | 513 km | 0.040 m | 0.048 m | 0.026 m/s | 0.77° |

解读：

- **纯惯导**：漂移与器件等级一致——消费级 ICM20602 明显最差（千公里级），三款工业级相当
  （数百公里级）。注意该数据集静置段只有 0.77 s，零偏估计噪声大，纯惯导漂移主要由“真实零偏
  的实现值”决定，不完全等于手册标称零偏不稳定性的排序。
- **组合**：以上为**自主对准 + 软门限野值防护**的默认结果。三款 IMU 仍达到厘米级
  （水平 4 cm 左右、3D 4~7 cm）；ADIS16460 因其陀螺噪声更大（ARW 0.2 deg/√hr），
  初始收敛瞬态更强，水平约 15 cm。若把 `"align"` 改为 `"truth"` 并放宽门限，
  可复现早期基准（四款水平 3~4 cm）。速度误差约 2.5~7.5 cm/s，航向约 0.7~0.8°；
  横滚/俯仰约 1~1.5°，属 MEMS 松组合的典型水平（姿态主要通过 1 Hz 速度辅助观测，收敛较慢）。

## 8. WebGIS 轨迹回放

```bat
cd web
python -m http.server 8000
```

浏览器打开 `http://localhost:8000`：地图上叠加真值与 8 条解算轨迹，可在左侧勾选图层、
悬停查看各实验误差统计。底图使用 OpenStreetMap（需要联网）。页面读取 `web/` 目录下的
`summary.json` 与 `trajectories.geojson`（已随最近一次运行结果复制好；重新运行解算后
再复制一遍即可）。

## 8.1 新版前后端交互平台（webapp/，推荐）

`web/` 是早期静态页面；`webapp/` 是升级版的前后端交互平台：

- **后端**：`webapp/backend/server.py`（纯 Python 标准库，零依赖），提供
  `/api/summary`、`/api/trajectory`、`/api/errors`、`/api/gnss`、`/api/truth` 等数据接口和
  `/api/run`（前端一键触发 C++ 解算），并托管前端静态资源。
- **前端**：Vue 3 + Vue Router + Pinia（“三件套”，本地 vendor 免构建）+
  ECharts 图表 + **CesiumJS 三维地球**。
- 功能：Esri 卫星影像三维底图（可旋转/俯仰视角）、真值/轨迹/GNSS 点图层（含高程）、
  时间轴拖动/倍速回放、当前点与航向标记、跟随视角、误差时序曲线（位置/速度/姿态）、
  四款 IMU 横向对比、速度与高程剖面、暗色玻璃拟态界面。

启动（二选一）：

```bat
webapp\start.bat                       rem 启动后端并自动打开浏览器
python webapp\backend\server.py --port 8000   rem 仅启动后端
```

浏览器访问 `http://127.0.0.1:8000`。地图底图与地名标注来自 Esri 在线影像服务（需联网）。
在页面右上角“运行实验”可触发 C++ 解算（全部 8 组约 3 分钟，结果刷新后图表自动更新）。

## 8.2 VS Code 调试启动

已内置 `.vscode/launch.json` 与 `tasks.json`，打开「运行和调试」面板选择配置后按 F5：

| 配置 | 作用 |
| --- | --- |
| 前后端一键调试（后端 + Chrome） | 后台启动 Python 后端，再用 Chrome 打开页面 |
| Python 后端 | 调试 `webapp/backend/server.py`（需 Python 扩展） |
| 浏览器前端（Chrome / Edge） | 前端断点调试，前提是后端已在 8000 端口运行 |
| C++ 解算程序（gdb） | 调试 `build/navsim.exe`，启动前自动执行 Debug 构建 |

说明：

- C++ 调试使用 MSYS2 的 gdb（`C:\msys64\ucrt64\bin\gdb.exe`），断点、单步、看变量都可直接
  在 `src/*.cpp` 里进行；该配置会先跑 `build_debug.bat` 生成含 `-g` 符号的 Debug 版本。
- Debug 版未开优化、运行较慢；正常跑 8 组实验时请切换回「C++ 编译(Release)」任务或直接
  运行 `build.bat` 恢复 Release 版。
- 前端是免构建的普通 JS，`webRoot` 已指向 `webapp/frontend`，在 `js/*.js` 里打断点即可生效。
- 「浏览器前端」单独启动时要求后端已在运行（端口 8000 被占用时，「一键调试」的预任务会失败）。

前端目录说明：

```text
webapp/
├── backend/server.py      # 后端 API（标准库 http.server）
├── start.bat              # 一键启动
└── frontend/
    ├── index.html         # 入口
    ├── vendor/            # 本地化的 Vue/Router/Pinia/ECharts/Cesium
    ├── css/style.css      # 暗色主题
    └── js/                # 应用代码（api / stores / router / components）
```

> 若以后想迁移到 Vite 工程化开发，组件逻辑可直接搬进 `.vue` 单文件组件，接口层
> `js/api.js` 与 Pinia `js/stores.js` 无需改动。

## 9. 已知问题与后续方向

已实现（本版）：自主初始对准、圆锥/划桨补偿、IMU 标定模型、新息软/硬门限野值拒绝、
GNSS 中断检测与滤波器重初始化、GNSS 延迟补偿、在线流式引擎、Joseph 协方差更新、Cesium 三维地图。

后续方向：

- 组合模式的横滚/俯仰误差（约 1°）尚未完全收敛，可进一步调 Q/R、加入更精确的 GNSS 速度模型
  （Doppler）或紧组合。
- 纯惯导对 4 款 IMU 的区分度受限于 0.77 s 静置段，可加“GNSS 中断外推”测试脚本
  （引擎已支持 `max_outage_s`，只需人为屏蔽一段 GNSS 量测）以放大差异。
- 可继续扩展：27 状态滤波器（在线估计标度因数/交叉耦合）、紧组合、因子图优化
  （数据集论文即 FGO 方向）。

## 10. 数据致谢

数据集来自武汉大学多源智能导航实验室（i2Nav）。学术使用请致谢并引用：
Tang Hailiang, Zhang Tisheng, Niu Xiaoji, Fan Jing, Liu Jingnan,
“Impact of the Earth Rotation Compensation on MEMS-IMU Preintegration of
Factor Graph Optimization,” IEEE Sensors Journal, 2022.
