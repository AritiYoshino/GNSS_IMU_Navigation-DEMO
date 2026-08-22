#pragma once

#include "experiment.hpp"

#include <string>
#include <vector>

namespace nav {

void write_trajectory_csv(const std::string& path, const ExperimentResult& r);
// Plain, whitespace-separated trajectory for the standalone INS diagnostic
// script.  Deliberately has no header so it can be read with numpy.loadtxt().
void write_ins_result_txt(const std::string& path, const ExperimentResult& r);
void write_error_csv(const std::string& path, const ExperimentResult& r);
void write_summary_csv(const std::string& path,
                       const std::vector<ExperimentResult>& rs);
void write_summary_json(const std::string& path,
                        const std::vector<ExperimentResult>& rs);
void write_geojson(const std::string& path,
                   const std::vector<ExperimentResult>& rs);

}  // namespace nav
