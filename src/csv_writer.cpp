#include "sim/csv_writer.hpp"

#include <fstream>
#include <iomanip>
#include <iostream>

namespace sim {

bool write_csv(const std::string& path, const RunResult& result,
               const std::vector<Column>& extra) {
    std::ofstream f(path);
    if (!f) {
        std::cerr << "  [warning] could not open " << path << " for writing\n";
        return false;
    }

    f << "time_s,setpoint,measurement,output";
    for (const auto& column : extra) f << ',' << column.first;
    f << '\n';

    f << std::fixed << std::setprecision(6);
    for (std::size_t k = 0; k < result.t.size(); ++k) {
        f << result.t[k] << ',' << result.setpoint[k] << ',' << result.measurement[k]
          << ',' << result.output[k];
        for (const auto& column : extra) f << ',' << column.second[k];
        f << '\n';
    }
    return true;
}

} // namespace sim
