#pragma once

#include "sim/simulator.hpp"

#include <string>
#include <utility>
#include <vector>

namespace sim {

using Column = std::pair<std::string, std::vector<double>>;

// Columns 1-4 are always time, setpoint, measurement, output; anything extra
// (the comparison trace) is appended after them.
bool write_csv(const std::string& path, const RunResult& result,
               const std::vector<Column>& extra = {});

} // namespace sim
