#pragma once

#include "core/problem.hpp"
#include "core/solver_types.hpp"

#include <cstdint>
#include <vector>

namespace robot {

struct SAOptions {
    std::uint32_t seed = 42;
    int iterations = 120000;          // Total SA evaluations across all restarts
    int restarts = 3;                 // Number of cooling cycles (0th warm-starts from MultiGreedy+2opt)
    double initial_temp = 0.0;        // <= 0 auto-calibrates from sampled move deltas
    double final_temp_ratio = 1e-4;   // T_end = T0 * final_temp_ratio
    bool polish_best = true;          // Apply bounded 2-opt + relocate polish at end of each restart
    bool record_convergence = true;
    bool record_improvements = false; // Also timestamp the seed and every new best for time budgets.
};

struct GAOptions {
    std::uint32_t seed = 42;
    int population_size = 64;
    int generations = 150;
    int elite_count = 4;
    int tournament_k = 3;
    double crossover_rate = 0.90;
    double mutation_rate = 0.25;
    bool memetic_local_search = true; // Memetic GA + bounded 2-opt/relocate education
    double local_search_prob = 0.30;  // Probability of educating a newly created child
    int local_search_budget = 12;     // Max improving passes per education call
    bool record_convergence = true;
};

// Apply the same budget limits to direct solver calls and exported settings.
SAOptions effective_sa_options(SAOptions options) noexcept;
GAOptions effective_ga_options(GAOptions options) noexcept;

// Fast prefix-sum route state enabling exact O(1) delta evaluation for
// 2-opt reversals, Relocate/Or-opt block moves, and pairwise Swaps.
// Exposed so unit tests can directly verify every O(1) delta formula against compute_energy().
struct FastRouteState {
    const DistanceMatrix* dm = nullptr;
    const std::vector<double>* weights = nullptr;
    double w_base = 0.0;
    std::vector<int> route;          // 0-based point indices, length n
    std::vector<int> v;              // padded [origin, route..., origin], length n+2
    std::vector<double> carried;     // carried weight leaving v[k], length n+1
    std::vector<double> pref_dist;   // sum of edge distances before v[k], length n+2
    std::vector<double> pref_ed;     // sum of edge energies before v[k], length n+2
    double energy = 0.0;

    void init(
        const DistanceMatrix& dist_mat,
        const std::vector<double>& item_weights,
        double base_weight,
        const std::vector<int>& initial_route
    );
    void rebuild_from(std::size_t start_k);

    // 1-based positions inside v[1..n].
    double delta_2opt(int l, int r) const noexcept;
    void apply_2opt(int l, int r);

    // Move contiguous block [a, b] (1-based) so it sits right after position `after_pos`
    // (0-based edge index: 0 means at front after origin; outside [a-1, b]).
    double delta_or_opt(int a, int b, int after_pos) const noexcept;
    void apply_or_opt(int a, int b, int after_pos);

    // Swap positions i and j (1-based, i < j).
    double delta_swap(int i, int j) const noexcept;
    void apply_swap(int i, int j);
};

// Simulated Annealing with composite O(1) neighborhoods (2-opt / Relocate / Or-opt / Swap),
// automatic initial temperature calibration, multi-restart cooling, and priority preservation.
SolveResult solve_simulated_annealing(
    const ProblemInstance& inst,
    const SolveOptions& opts = {},
    const SAOptions& sa_opts = {}
);

// Genetic Algorithm (optionally Memetic GA + 2-opt/relocate) with Segmented Order Crossover (OX),
// tournament selection, elitism, stagnation-adaptive mutation, and priority preservation.
SolveResult solve_genetic_algorithm(
    const ProblemInstance& inst,
    const SolveOptions& opts = {},
    const GAOptions& ga_opts = {}
);

} // namespace robot
