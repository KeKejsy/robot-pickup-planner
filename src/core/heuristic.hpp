#pragma once

#include "core/problem.hpp"
#include "core/solver_types.hpp"

#include <cstdint>
#include <vector>

namespace robot {

enum class GreedyStrategy {
    NearestNeighbor,
    HeaviestLast,
    WeightedNearest,
    CheapestInsertion,
};

const char* greedy_strategy_name(GreedyStrategy strategy) noexcept;

// Constructs a feasible route (respecting priority constraint if enabled) using a greedy rule.
SolveResult solve_greedy(
    const ProblemInstance& inst,
    GreedyStrategy strategy,
    const SolveOptions& opts = {}
);

// Runs load-aware 2-opt local search in-place using O(1) prefix-sum delta evaluation.
// Reversals are strictly contained within [0, split_idx) and [split_idx, N) so priority
// constraints remain satisfied when split_idx is the count of priority points.
// Returns the number of accepted improving moves.
std::uint64_t improve_2opt_inplace(
    const DistanceMatrix& dm,
    const std::vector<double>& weights,
    double w_base,
    std::vector<int>& route,
    int split_idx = 0
);

// Runs a specific greedy constructor followed by load-aware 2-opt improvement.
SolveResult solve_greedy_2opt(
    const ProblemInstance& inst,
    GreedyStrategy strategy,
    const SolveOptions& opts = {}
);

// Runs all greedy constructors + 2-opt and returns the lowest-energy feasible result.
SolveResult solve_multi_greedy_2opt(
    const ProblemInstance& inst,
    const SolveOptions& opts = {}
);

} // namespace robot
