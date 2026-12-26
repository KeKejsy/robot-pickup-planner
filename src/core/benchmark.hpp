#pragma once

#include "core/problem.hpp"

#include <cstdint>
#include <string>

namespace robot {

enum class WeightDistribution {
    Uniform,
    Skewed,
    Extreme,
};

const char* weight_distribution_name(WeightDistribution dist) noexcept;

// Computes Spearman rank correlation between item weight and pickup position [1..N].
// +1.0 => strictly lightest-first (heaviest last); -1.0 => strictly heaviest-first.
double compute_spearman_weight_order(const ProblemInstance& inst, const std::vector<int>& route);

// Generates a deterministic benchmark instance with unique IDs [1..N].
// W_base is set to w_base_ratio * sum(weights).
ProblemInstance generate_benchmark_instance(
    int n,
    WeightDistribution dist,
    double w_base_ratio,
    double coord_range,
    std::uint32_t seed
);

// Reuse one ranking (including one random permutation) for every prefix size.
ProblemInstance priority_variant(
    const ProblemInstance& base, const std::string& type, int count, std::uint32_t ranking_seed
);

// Runs the complete Stage 5 controlled experiment suite and writes CSV tables to out_dir:
//   - exp_a_weight_order.csv        (weight-vs-order correlation across algorithms)
//   - exp_a_two_cluster_switch.csv  (critical heavy-item tradeoff: early/mid vs last)
//   - exp_b_priority_penalty.csv    (exact N=16 + SA N=100 Price of Priority sweep)
//   - exp_c_scaling.csv             (N=6..500 accuracy, pruning, runtime, memory)
//   - exp_c_convergence.csv         (SA vs Plain GA vs MemeticGA on N=200 and N=500)
// Also writes two showcase CSVs into data_prio_dir if non-empty.
void run_all_experiments(const std::string& out_dir, const std::string& data_prio_dir = "");

} // namespace robot
