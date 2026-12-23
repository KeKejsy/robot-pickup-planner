#pragma once

#include "core/metaheuristic.hpp"

#include <string>
#include <vector>

namespace robot {

// Serialize at solve time so later GUI edits cannot rewrite a run's metadata.
std::string convergence_header(
    const std::string& source, const std::string& input, const ProblemInstance& inst,
    const SolveOptions& opts, const SAOptions& sa, const GAOptions& ga
);

void export_convergence_csv(
    const std::string& path, const std::string& header,
    const std::vector<const SolveResult*>& results
);

} // namespace robot
