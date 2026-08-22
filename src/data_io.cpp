#include "data_io.hpp"

#include <fstream>
#include <cmath>
#include <sstream>
#include <stdexcept>

namespace nav {

namespace {

// 把一行以空白分隔的文本解析成 double 序列。
// 空行、表头行等非数值行会得到空向量，由调用方按列数过滤。
std::vector<double> parse_line(const std::string& line) {
  std::istringstream iss(line);
  std::vector<double> v;
  double x;
  while (iss >> x) v.push_back(x);
  return v;
}

}  // namespace

std::vector<ImuSample> load_algo_imu(const std::string& path) {
  std::ifstream f(path);
  if (!f) throw std::runtime_error("cannot open Algo IMU file: " + path);
  std::vector<ImuSample> out;
  std::string line;
  while (std::getline(f, line)) {
    if (line.rfind("$ALGOIMU", 0) != 0) continue; // 等待 GNSS 周/周内秒有效
    for (char& c : line) if (c == ',' || c == '*') c = ' ';
    std::istringstream ss(line);
    std::string tag; int week = 0, status = 0; double t, unused, gx, gy, gz, ax, ay, az;
    if (!(ss >> tag >> week >> t >> unused >> gx >> gy >> gz >> ax >> ay >> az >> status)) continue;
    ImuSample s;
    s.t = t;
    // 原始字段是机体系角速度(deg/s)和比力(g)，转换为本引擎的采样增量。
    constexpr double dt = 0.01;
    s.dth = Vec3(gx, gy, gz) * (DEG2RAD * dt);
    s.dv = Vec3(ax, ay, az) * (9.80665 * dt);
    out.push_back(s);
  }
  return out;
}

std::vector<GnssSample> load_gga(const std::string& path, double time_offset_s) {
  std::ifstream f(path);
  if (!f) throw std::runtime_error("cannot open GGA file: " + path);
  std::vector<GnssSample> out;
  std::string line; double previous = -1.0, day_offset = 0.0;
  while (std::getline(f, line)) {
    if (line.rfind("$GPGGA,", 0) != 0 && line.rfind("$GNGGA,", 0) != 0) continue;
    for (char& c : line) if (c == ',' || c == '*') c = ' ';
    std::istringstream ss(line);
    std::string tag, utc, lat_s, ns, lon_s, ew, alt_unit, geoid_unit, age, station;
    int quality = 0, satellites = 0; double hdop = 0, altitude = 0, geoid = 0;
    if (!(ss >> tag >> utc >> lat_s >> ns >> lon_s >> ew >> quality >> satellites >> hdop >> altitude >> alt_unit >> geoid >> geoid_unit >> age >> station) || quality <= 0) continue;
    const double hh = std::stod(utc.substr(0, 2));
    const double mm = std::stod(utc.substr(2, 2));
    const double sec = std::stod(utc.substr(4));
    double tod = hh * 3600 + mm * 60 + sec;
    if (previous >= 0 && tod + day_offset < previous - 43200) day_offset += 86400;
    previous = tod + day_offset;
    const double lat_ddmm = std::stod(lat_s), lon_ddmm = std::stod(lon_s);
    const double lat = std::floor(lat_ddmm / 100) + std::fmod(lat_ddmm, 100) / 60;
    const double lon = std::floor(lon_ddmm / 100) + std::fmod(lon_ddmm, 100) / 60;
    GnssSample s;
    s.t = previous + time_offset_s;
    s.llh = Vec3((ns == "S" ? -lat : lat) * DEG2RAD, (ew == "W" ? -lon : lon) * DEG2RAD, altitude + geoid);
    // GGA 的 HDOP 不是严格标准差；以保守的水平/垂向噪声构造 EKF R。
    const double horizontal = std::max(1.5, hdop * 1.5);
    s.std = Vec3(horizontal, horizontal, std::max(3.0, hdop * 2.5));
    out.push_back(s);
  }
  return out;
}

std::vector<TruthSample> gnss_reference(const std::vector<GnssSample>& gnss) {
  std::vector<TruthSample> out;
  if (gnss.empty()) return out;
  out.reserve(gnss.size());
  const Vec3 ref = gnss.front().llh;
  for (size_t i = 0; i < gnss.size(); ++i) {
    TruthSample s; s.t = gnss[i].t; s.llh = gnss[i].llh;
    if (i > 0) {
      const double dt = gnss[i].t - gnss[i - 1].t;
      if (dt > 1e-4) s.vn = (llh2ned(gnss[i].llh, ref) - llh2ned(gnss[i - 1].llh, ref)) / dt;
    }
    out.push_back(s);
  }
  return out;
}

// 读取 IMU 原始增量文件：每行至少 7 列，格式为
//   t  dth_x  dth_y  dth_z  dv_x  dv_y  dv_z
// 列数不足的行（表头/注释等）自动跳过。
std::vector<ImuSample> load_imu(const std::string& path) {
  std::ifstream f(path);
  if (!f) throw std::runtime_error("cannot open IMU file: " + path);
  std::vector<ImuSample> out;
  std::string line;
  while (std::getline(f, line)) {
    const auto v = parse_line(line);
    if (v.size() < 7) continue;
    ImuSample s;
    s.t = v[0];
    s.dth = Vec3(v[1], v[2], v[3]);   // 角度增量 (rad)
    s.dv = Vec3(v[4], v[5], v[6]);    // 速度增量 (m/s)
    out.push_back(s);
  }
  return out;
}

// 读取 GNSS 定位文件：每行至少 7 列，格式为
//   t  lat_deg  lon_deg  h_m  stdN  stdE  stdU
// 经纬度由度转弧度存储；标准差单位为 m，供 EKF 构造测量噪声矩阵。
std::vector<GnssSample> load_gnss(const std::string& path) {
  std::ifstream f(path);
  if (!f) throw std::runtime_error("cannot open GNSS file: " + path);
  std::vector<GnssSample> out;
  std::string line;
  while (std::getline(f, line)) {
    const auto v = parse_line(line);
    if (v.size() < 7) continue;
    GnssSample s;
    s.t = v[0];
    s.llh = Vec3(v[1] * DEG2RAD, v[2] * DEG2RAD, v[3]);
    s.std = Vec3(v[4], v[5], v[6]);
    out.push_back(s);
  }
  return out;
}

// 读取真值文件：每行至少 11 列，格式为
//   GNSS周  周内秒  lat_deg  lon_deg  h_m  vN  vE  vD  roll  pitch  yaw
// 第 1 列 GNSS 周在本数据集中为占位符 0，实际只使用第 2~11 列。
std::vector<TruthSample> load_truth(const std::string& path) {
  std::ifstream f(path);
  if (!f) throw std::runtime_error("cannot open truth file: " + path);
  std::vector<TruthSample> out;
  std::string line;
  while (std::getline(f, line)) {
    const auto v = parse_line(line);
    if (v.size() < 11) continue;
    TruthSample s;
    s.t = v[1];   // 周内秒
    s.llh = Vec3(v[2] * DEG2RAD, v[3] * DEG2RAD, v[4]);
    s.vn = Vec3(v[5], v[6], v[7]);       // NED 速度 (m/s)
    s.euler = Vec3(v[8] * DEG2RAD, v[9] * DEG2RAD, v[10] * DEG2RAD);
    out.push_back(s);
  }
  return out;
}

}  // namespace nav
