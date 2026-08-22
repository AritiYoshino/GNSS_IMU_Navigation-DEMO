#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cmath>

namespace nav {

constexpr double PI = 3.14159265358979323846;
constexpr double DEG2RAD = PI / 180.0;
constexpr double RAD2DEG = 180.0 / PI;
constexpr double WGS84_A = 6378137.0;
constexpr double WGS84_F = 1.0 / 298.257223563;
constexpr double WGS84_E2 = WGS84_F * (2.0 - WGS84_F);
constexpr double OMEGA_IE = 7.2921151467e-5;

using Vec2 = Eigen::Vector2d;
using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
using Quat = Eigen::Quaterniond;

struct NavState {
  double t = 0.0;
  Vec3 llh = Vec3::Zero();
  Vec3 vn = Vec3::Zero();
  Quat qbn = Quat::Identity();
  Vec3 bg = Vec3::Zero();
  Vec3 ba = Vec3::Zero();
};

inline Mat3 skew(const Vec3& v) {
  Mat3 s;
  s << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
  return s;
}

inline double gravity(double lat_rad, double h_m) {
  const double s = std::sin(lat_rad);
  const double g0 = 9.7803253359 * (1.0 + 0.00193185265241 * s * s) /
                    std::sqrt(1.0 - WGS84_E2 * s * s);
  return g0 - 3.0877e-6 * h_m;
}

inline void radii(double lat_rad, double& rm, double& rn) {
  const double s = std::sin(lat_rad);
  const double w = 1.0 - WGS84_E2 * s * s;
  rm = WGS84_A * (1.0 - WGS84_E2) / std::pow(w, 1.5);
  rn = WGS84_A / std::sqrt(w);
}

inline Vec3 llh2ned(const Vec3& llh, const Vec3& ref) {
  double rm, rn;
  radii(ref[0], rm, rn);
  return Vec3((llh[0] - ref[0]) * (rm + ref[2]),
              (llh[1] - ref[1]) * (rn + ref[2]) * std::cos(ref[0]),
              -(llh[2] - ref[2]));
}

inline Vec3 ned2llh(const Vec3& ned, const Vec3& ref) {
  double rm, rn;
  radii(ref[0], rm, rn);
  return Vec3(ref[0] + ned[0] / (rm + ref[2]),
              ref[1] + ned[1] / ((rn + ref[2]) * std::cos(ref[0])),
              ref[2] - ned[2]);
}

inline Mat3 euler2dcm(double roll, double pitch, double yaw) {
  const double sr = std::sin(roll), cr = std::cos(roll);
  const double sp = std::sin(pitch), cp = std::cos(pitch);
  const double sy = std::sin(yaw), cy = std::cos(yaw);
  Mat3 C;
  // C_b^n, NED navigation frame, aerospace 3-2-1 Euler convention:
  // roll about body x, pitch about body y, yaw from north towards east.
  C << cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy,
       cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy,
       -sp,     sr * cp,                cr * cp;
  return C;
}

inline void dcm2euler(const Mat3& C, double& roll, double& pitch, double& yaw) {
  roll = std::atan2(C(2, 1), C(2, 2));
  pitch = std::asin(-C(2, 0));
  yaw = std::atan2(C(1, 0), C(0, 0));
}

inline double wrap_pi(double a) {
  while (a > PI) a -= 2.0 * PI;
  while (a < -PI) a += 2.0 * PI;
  return a;
}

inline double wrap_2pi(double a) {
  while (a >= 2.0 * PI) a -= 2.0 * PI;
  while (a < 0.0) a += 2.0 * PI;
  return a;
}

}  // namespace nav
