#include "core/comparisons.hpp"

#include "core/benchmark.hpp"
#include "core/bitmask_dp.hpp"
#include "core/exact_solver.hpp"
#include "core/heuristic.hpp"
#include "core/metaheuristic.hpp"
#include "core/resources.hpp"

#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace robot {

std::optional<ConvergencePoint> best_by_deadline(const SolveResult& result, double budget_ms) {
    if (result.elapsed_ms <= budget_ms) {
        const auto step = result.convergence.empty() ? 0 : result.convergence.back().iteration;
        return ConvergencePoint{step, result.elapsed_ms, result.energy, result.energy};
    }
    for (auto it = result.convergence.rbegin(); it != result.convergence.rend(); ++it) {
        if (it->elapsed_ms <= budget_ms) return *it;
    }
    return std::nullopt;
}

namespace {
constexpr unsigned trials = 12;
constexpr std::array budgets_ms{75, 150, 300};
using Path = std::filesystem::path;

std::ofstream table(const Path& path) {
    std::ofstream file(path);
    if (!file) throw std::runtime_error("Cannot write " + path.string());
    file.exceptions(std::ios::badbit | std::ios::failbit);
    file << std::fixed << std::setprecision(9);
    return file;
}

void check_solution(const ProblemInstance& inst, const SolveResult& r) {
    const double checked = compute_energy(inst, r.route);
    if (!r.respects_priority || !std::isfinite(r.energy) ||
        std::abs(checked - r.energy) > 1e-9 * (1.0 + checked)) {
        throw std::runtime_error("Invalid benchmark solution: " + r.algorithm);
    }
}

// C1 and C2 share the same runs. Rotate execution order to distribute warm-up effects.
void compare_searches(const Path& dir) {
    const auto inst = load_csv(bundled_path("data/large_n200_500/random_n200_seed42.csv"));
    auto runs = table(dir / "seeds.csv");
    auto times = table(dir / "budgets.csv");
    runs << "# random_n200_seed42.csv, priority=none, SA=4500000 iterations/3 restarts, "
            "MemeticGA=64 individuals/200 generations/12 local passes\n"
         << "seed,algorithm,energy,elapsed_ms\n";
    times << "# Same runs as seeds.csv, elapsed since solver entry including initialization\n"
          << "seed,algorithm,budget_ms,status,observed_ms,iteration,energy\n";
    for (unsigned i = 0; i < trials; ++i) {
        SAOptions sa;
        sa.seed = 42 + i;
        sa.iterations = 4500000;
        sa.record_improvements = true;
        GAOptions ga;
        ga.seed = sa.seed;
        ga.generations = 200;
        for (unsigned j = 0; j < 3; ++j) {
            SolveResult r;
            switch ((i + j) % 3) {
                case 0: r = solve_multi_greedy_2opt(inst); break;
                case 1: r = solve_simulated_annealing(inst, {}, sa); break;
                default: r = solve_genetic_algorithm(inst, {}, ga); break;
            }
            check_solution(inst, r);
            runs << sa.seed << ',' << r.algorithm << ',' << r.energy << ',' << r.elapsed_ms << '\n';
            for (const int budget : budgets_ms) {
                times << sa.seed << ',' << r.algorithm << ',' << budget << ',';
                if (const auto p = best_by_deadline(r, budget)) {
                    times << (r.elapsed_ms <= budget ? "finished" : "checkpoint") << ','
                          << p->elapsed_ms << ',' << p->iteration << ',' << p->best_energy << '\n';
                } else {
                    times << "unavailable,,,\n";
                }
            }
        }
    }
    runs.close();
    times.close();
}

// C3. The base, its weights, the random ranking and the solver seed stay fixed within a block.
void compare_priority(const Path& dir) {
    auto file = table(dir / "priority.csv");
    file << "# skewed, W_base/sum_w=0.2, coord_range=20 or 40, ranking_seed=seed+10000, "
            "N=16 DP, N=100 SA (seed=42, 80000 iterations, 2 restarts)\n"
         << "seed,n,w_base,solver,type,count,fraction,ids,free_energy,priority_energy,penalty_pct\n";
    SAOptions sa;
    sa.iterations = 80000;
    sa.restarts = 2;
    sa.record_convergence = false;
    for (const int n : {16, 100}) {
        const auto counts = n == 16 ? std::array{2, 3, 5, 8} : std::array{10, 20, 30, 50};
        const auto solve = [&](const ProblemInstance& inst, bool priority) {
            SolveOptions options;
            options.use_priority = priority;
            auto r = n == 16 ? solve_bitmask_dp(inst, options) : solve_simulated_annealing(inst, options, sa);
            check_solution(inst, r);
            return r;
        };
        for (unsigned i = 0; i < trials; ++i) {
            const auto seed = 1000 + i;
            const auto base = generate_benchmark_instance(n, WeightDistribution::Skewed, 0.2,
                                                          n == 16 ? 20.0 : 40.0, seed);
            const auto free = solve(base, false);
            for (const auto* type : {"heavy_top", "light_bottom", "random"}) {
                for (int count : counts) {
                    const auto inst = priority_variant(base, type, count, seed + 10000);
                    const auto constrained = solve(inst, true);
                    std::string ids;
                    for (const auto& point : inst.points) {
                        if (!point.priority) continue;
                        if (!ids.empty()) ids += '|';
                        ids += std::to_string(point.id);
                    }
                    file << seed << ',' << n << ',' << base.w_base << ',' << free.algorithm << ','
                         << type << ',' << count << ',' << static_cast<double>(count) / n << ',' << ids << ','
                         << free.energy << ',' << constrained.energy << ','
                         << 100.0 * (constrained.energy - free.energy) / free.energy << '\n';
                }
            }
        }
    }
    file.close();
}

// C4. Each pair changes one switch. The unpruned baseline is the very same DFS.
void compare_components(const Path& dir) {
    auto file = table(dir / "ablation.csv");
    file << "# skewed, W_base/sum_w=0.2, coord_range=20, GA=64 individuals/50 generations, "
            "SA=120000 iterations/3 restarts, search seed=instance seed\n"
         << "seed,n,component,off_energy,on_energy,off_ms,on_ms,off_nodes,on_nodes\n";
    for (unsigned i = 0; i < trials; ++i) {
        const auto seed = 2000 + i;
        const auto small = generate_benchmark_instance(9, WeightDistribution::Skewed, 0.2, 20, seed);
        const auto large = generate_benchmark_instance(100, WeightDistribution::Skewed, 0.2, 20, seed);
        auto pair = [&](const ProblemInstance& inst, const char* name, const SolveResult& off, const SolveResult& on) {
            check_solution(inst, off);
            check_solution(inst, on);
            file << seed << ',' << inst.points.size() << ',' << name << ',' << off.energy << ',' << on.energy
                 << ',' << off.elapsed_ms << ',' << on.elapsed_ms << ',';
            if (off.is_exact) {
                if (std::abs(on.energy - off.energy) > 1e-9 * (1.0 + off.energy))
                    throw std::runtime_error("DFS optima disagree");
                file << off.states_explored << ',' << on.states_explored;
            } else {
                file << ',';
            }
            file << '\n';
        };
        const auto cold = solve_backtracking(small);
        pair(small, "pruning", solve_backtracking(small, {}, false, false), cold);
        pair(small, "warm_start", cold, solve_backtracking(small, {}, true));
        const auto nn = GreedyStrategy::NearestNeighbor;
        pair(large, "nn_2opt", solve_greedy(large, nn), solve_greedy_2opt(large, nn));
        GAOptions ga;
        ga.seed = seed;
        ga.generations = 50;
        ga.memetic_local_search = false;
        const auto plain = solve_genetic_algorithm(large, {}, ga);
        ga.memetic_local_search = true;
        pair(large, "ga_local_search", plain, solve_genetic_algorithm(large, {}, ga));
        SAOptions sa;
        sa.seed = seed;
        sa.polish_best = false;
        const auto raw = solve_simulated_annealing(large, {}, sa);
        sa.polish_best = true;
        pair(large, "sa_polish", raw, solve_simulated_annealing(large, {}, sa));
    }
    file.close();
}
} // namespace

void run_comparisons(const std::string& out_dir) {
    const Path dir(out_dir);
    std::filesystem::create_directories(dir);
    std::cout << "[comparisons] Paired seeds and wall-clock budgets\n";
    compare_searches(dir);
    std::cout << "[comparisons] Controlled priority assignments\n";
    compare_priority(dir);
    std::cout << "[comparisons] Ablations\n";
    compare_components(dir);
    std::cout << "[comparisons] Completed -> " << out_dir << '\n';
}

} // namespace robot
