#pragma once

#include "core/problem.hpp"
#include "core/solver_types.hpp"

namespace robot {

// Exact full-permutation enumeration (intended for N <= 10; throws if N > 12).
SolveResult solve_brute_force(const ProblemInstance& inst, const SolveOptions& opts = {});

// Exact branch-and-bound DFS with admissible disjoint outgoing-edge lower bound
// (intended for N <= 14; throws if N > 16).
// When warm_start is true, initializes upper bound from a greedy + 2-opt feasible route.
// Disable pruning only for small controlled comparisons using the same DFS order.
SolveResult solve_backtracking(
    const ProblemInstance& inst,
    const SolveOptions& opts = {},
    bool warm_start = false,
    bool pruning = true
);

} // namespace robot
