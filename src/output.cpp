#include "output.hpp"

#include <json.hpp>

#include <fstream>
#include <iomanip>

namespace nav {

using json = nlohmann::json;

void write_trajectory_csv(const std::string& path, const ExperimentResult& r) {
  std::ofstream f(path);
  f << std::setprecision(12);
  f << "t_sow,lat_deg,lon_deg,h_m,vn_ms,ve_ms,vd_ms,roll_deg,pitch_deg,yaw_deg\n";
  for (const auto& p : r.traj) {
    f << p.t << "," << p.llh[0] * RAD2DEG << "," << p.llh[1] * RAD2DEG << ","
      << p.llh[2] << "," << p.vn[0] << "," << p.vn[1] << "," << p.vn[2] << ","
      << p.euler[0] * RAD2DEG << "," << p.euler[1] * RAD2DEG << ","
      << wrap_2pi(p.euler[2]) * RAD2DEG << "\n";
  }
}

void write_ins_result_txt(const std::string& path,
                          const ExperimentResult& r) {
  std::ofstream f(path);
  f << std::setprecision(12);
  for (const auto& p : r.traj) {
    // t lat_deg lon_deg h vN vE vD roll_deg pitch_deg yaw_deg
    f << p.t << " " << p.llh[0] * RAD2DEG << " "
      << p.llh[1] * RAD2DEG << " " << p.llh[2] << " "
      << p.vn[0] << " " << p.vn[1] << " " << p.vn[2] << " "
      << p.euler[0] * RAD2DEG << " " << p.euler[1] * RAD2DEG << " "
      << wrap_2pi(p.euler[2]) * RAD2DEG << "\n";
  }
}

void write_error_csv(const std::string& path, const ExperimentResult& r) {
  std::ofstream f(path);
  f << std::setprecision(12);
  f << "t_sow,dN_m,dE_m,dD_m,dVn_ms,dVe_ms,dVd_ms,dRoll_deg,dPitch_deg,"
       "dYaw_deg,hor_m,3d_m\n";
  for (const auto& p : r.errors) {
    const double hor = std::hypot(p.dpos[0], p.dpos[1]);
    f << p.t << "," << p.dpos[0] << "," << p.dpos[1] << "," << p.dpos[2] << ","
      << p.dvel[0] << "," << p.dvel[1] << "," << p.dvel[2] << ","
      << p.datt[0] * RAD2DEG << "," << p.datt[1] * RAD2DEG << ","
      << p.datt[2] * RAD2DEG << "," << hor << "," << p.dpos.norm() << "\n";
  }
}

void write_summary_csv(const std::string& path,
                       const std::vector<ExperimentResult>& rs) {
  std::ofstream f(path);
  f << "imu,mode,reference,posN_rms_m,posE_rms_m,posD_rms_m,posHor_rms_m,pos3d_rms_m,"
       "pos3d_max_m,velN_rms_ms,velE_rms_ms,velD_rms_ms,roll_rms_deg,"
       "pitch_rms_deg,yaw_rms_deg\n";
  f << std::setprecision(6);
  for (const auto& r : rs) {
    const Metrics& m = r.metrics;
    f << r.imu << "," << r.mode << "," << r.reference << "," << m.pos_n_rms << "," << m.pos_e_rms
      << "," << m.pos_d_rms << "," << m.pos_hor_rms << "," << m.pos_3d_rms
      << "," << m.pos_3d_max << "," << m.vel_n_rms << "," << m.vel_e_rms << ","
      << m.vel_d_rms << "," << m.att_roll_rms << "," << m.att_pitch_rms << ","
      << m.att_yaw_rms << "\n";
  }
}

void write_summary_json(const std::string& path,
                        const std::vector<ExperimentResult>& rs) {
  json arr = json::array();
  for (const auto& r : rs) {
    const Metrics& m = r.metrics;
    arr.push_back({{"imu", r.imu},
                   {"mode", r.mode},
                   {"reference", r.reference},
                   {"pos_n_rms_m", m.pos_n_rms},
                   {"pos_e_rms_m", m.pos_e_rms},
                   {"pos_d_rms_m", m.pos_d_rms},
                   {"pos_hor_rms_m", m.pos_hor_rms},
                   {"pos_3d_rms_m", m.pos_3d_rms},
                   {"pos_3d_max_m", m.pos_3d_max},
                   {"vel_n_rms_ms", m.vel_n_rms},
                   {"vel_e_rms_ms", m.vel_e_rms},
                   {"vel_d_rms_ms", m.vel_d_rms},
                   {"roll_rms_deg", m.att_roll_rms},
                   {"pitch_rms_deg", m.att_pitch_rms},
                   {"yaw_rms_deg", m.att_yaw_rms}});
  }
  std::ofstream f(path);
  f << arr.dump(2) << "\n";
}

void write_geojson(const std::string& path,
                   const std::vector<ExperimentResult>& rs) {
  json fc = {{"type", "FeatureCollection"}, {"features", json::array()}};

  auto add_line = [&](const std::string& name, const std::string& mode,
                      const std::string& color,
                      const std::vector<TrajectoryPoint>& pts) {
    json coords = json::array();
    for (const auto& p : pts)
      coords.push_back({p.llh[1] * RAD2DEG, p.llh[0] * RAD2DEG});
    fc["features"].push_back(
        {{"type", "Feature"},
         {"properties", {{"name", name}, {"mode", mode}, {"color", color}}},
         {"geometry",
          {{"type", "LineString"}, {"coordinates", std::move(coords)}}}});
  };

  if (!rs.empty()) add_line("truth", "truth", "#111111", rs.front().truth_traj);
  for (const auto& r : rs) {
    const std::string key = r.imu + "_" + r.mode;
    add_line(key, r.mode,
             r.mode == "ekf" ? "#d62728" : "#1f77b4", r.traj);
  }

  std::ofstream f(path);
  f << fc.dump() << "\n";
}

}  // namespace nav
