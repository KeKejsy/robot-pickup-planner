#pragma once

#include "core/problem.hpp"
#include "core/solver_types.hpp"

#include <cstdint>

namespace robot {

// Estimates memory (in bytes) required by the DP tables for (n points, p priority points).
std::uint64_t estimate_bitmask_dp_bytes(int n, int p);

// Exact bitmask dynamic programming solver, O(2^N * N^2) unconstrained.
// When priority constraint splits points into P priority and Q = N - P normal points,
// compresses state space into two coupled phases of sizes 2^P * P and 2^Q * Q
// (plus exact bridge transition between them), reducing states to 2^P + 2^Q - 2.
// Throws std::invalid_argument if state table would exceed max_memory_bytes (default 512 MiB).
SolveResult solve_bitmask_dp(
    const ProblemInstance& inst,
    const SolveOptions& opts = {},
    std::uint64_t max_memory_bytes = 512ull * 1024ull * 1024ull
);

} // namespace robot
