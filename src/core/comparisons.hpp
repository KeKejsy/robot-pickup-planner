#pragma once

#include "core/solver_types.hpp"

namespace robot {

// Best completed checkpoint at this deadline, including initialization costs.
// No interpolation or access to the final answer before it is available.
std::optional<ConvergencePoint> best_by_deadline(const SolveResult& result, double budget_ms);
void run_comparisons(const std::string& out_dir);

} // namespace robot
