#include "doctest.h"

#include "core/bitmask_dp.hpp"
#include "core/exact_solver.hpp"
#include "core/heuristic.hpp"
#include "core/metaheuristic.hpp"
#include "core/problem.hpp"
#include "core/solver_types.hpp"

#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>
#include <vector>

namespace {

robot::ProblemInstance make_random_instance(
    int n,
    std::mt19937& rng,
    double w_base,
    double w_min,
    double w_max,
    double prio_prob = 0.0
) {
    std::uniform_real_distribution<double> coord_dist(-10.0, 10.0);
    std::uniform_real_distribution<double> weight_dist(w_min, w_max);
    std::bernoulli_distribution prio_dist(prio_prob);

    robot::ProblemInstance inst;
    inst.w_base = w_base;
    inst.points.reserve(static_cast<std::size_t>(n));
    for (int i = 0; i < n; ++i) {
        inst.points.push_back({
            i + 1,
            coord_dist(rng),
            coord_dist(rng),
            weight_dist(rng),
            prio_dist(rng),
        });
    }
    return inst;
}

bool is_2opt_local_optimum(
    const robot::ProblemInstance& inst,
    const std::vector<int>& route,
    int split_idx
) {
    const int n = static_cast<int>(route.size());
    const double base_e = robot::compute_energy(inst, route);
    const double tol = 1e-8 * (1.0 + base_e);

    auto check_range = [&](int lo, int hi) {
        for (int l = lo; l < hi; ++l) {
            for (int r = l + 1; r <= hi; ++r) {
                std::vector<int> cand = route;
                std::reverse(cand.begin() + l, cand.begin() + (r + 1));
                if (robot::compute_energy(inst, cand) < base_e - tol) {
                    return false;
                }
            }
        }
        return true;
    };

    if (split_idx > 0 && split_idx < n) {
        return check_range(0, split_idx - 1) && check_range(split_idx, n - 1);
    }
    return check_range(0, n - 1);
}

} // namespace

TEST_CASE("All solvers handle N=0, N=1, N=2 edge cases") {
    for (int n : {0, 1, 2}) {
        std::mt19937 rng(100 + n);
        const auto inst = make_random_instance(n, rng, 10.0, 1.0, 8.0, 0.5);
        for (bool use_prio : {false, true}) {
            robot::SolveOptions opts;
            opts.use_priority = use_prio;
            opts.priority_mode = robot::PriorityMode::Manual;

            const auto bf = robot::solve_brute_force(inst, opts);
            const auto bt = robot::solve_backtracking(inst, opts, false);
            const auto dp = robot::solve_bitmask_dp(inst, opts);
            const auto g2 = robot::solve_multi_greedy_2opt(inst, opts);

            CHECK(bt.energy == doctest::Approx(bf.energy).epsilon(1e-9));
            CHECK(dp.energy == doctest::Approx(bf.energy).epsilon(1e-9));
            CHECK(g2.energy == doctest::Approx(bf.energy).epsilon(1e-9));
            CHECK(bf.respects_priority);
            CHECK(bt.respects_priority);
            CHECK(dp.respects_priority);
            CHECK(g2.respects_priority);
        }
    }
}

TEST_CASE("Cross-validate exact solvers and heuristics on unconstrained N <= 9 instances") {
    std::mt19937 rng(20261222);
    for (int trial = 0; trial < 30; ++trial) {
        const int n = 3 + (trial % 7); // N in [3, 9]
        double w_base = 10.0;
        double w_min = 0.5;
        double w_max = 12.0;
        if (trial == 0 || trial == 7) {
            // Degenerate TSP case (all weights zero)
            w_min = 0.0;
            w_max = 0.0;
        } else if (trial == 1 || trial == 8) {
            // Zero robot base weight (pure carried load)
            w_base = 0.0;
        } else if (trial % 5 == 0) {
            // Heavy-skewed weights
            w_base = 2.0;
            w_min = 0.1;
            w_max = 50.0;
        }

        auto inst = make_random_instance(n, rng, w_base, w_min, w_max);
        if (trial == 2) {
            // Duplicate coordinates edge case
            inst.points[1].x = inst.points[0].x;
            inst.points[1].y = inst.points[0].y;
        }

        const auto bf = robot::solve_brute_force(inst);
        const auto bt_cold = robot::solve_backtracking(inst, {}, false);
        const auto bt_warm = robot::solve_backtracking(inst, {}, true);
        const auto dp = robot::solve_bitmask_dp(inst);

        const double tol = 1e-8 * (1.0 + bf.energy);
        CHECK(std::abs(bt_cold.energy - bf.energy) <= tol);
        CHECK(std::abs(bt_warm.energy - bf.energy) <= tol);
        CHECK(std::abs(dp.energy - bf.energy) <= tol);

        for (auto strat : {
                 robot::GreedyStrategy::NearestNeighbor,
                 robot::GreedyStrategy::HeaviestLast,
                 robot::GreedyStrategy::WeightedNearest,
                 robot::GreedyStrategy::CheapestInsertion,
             }) {
            const auto g = robot::solve_greedy(inst, strat);
            const auto g2 = robot::solve_greedy_2opt(inst, strat);
            CHECK(g.energy >= bf.energy - tol);
            CHECK(g2.energy >= bf.energy - tol);
            CHECK(g2.energy <= g.energy + tol);
            CHECK(is_2opt_local_optimum(inst, g2.route, 0));
        }
    }
}

TEST_CASE("Cross-validate priority-constrained solvers and two-phase DP compression") {
    std::mt19937 rng(42);
    for (int trial = 0; trial < 25; ++trial) {
        const int n = 4 + (trial % 7); // N in [4, 10]
        auto inst = make_random_instance(n, rng, 8.0, 0.5, 20.0, 0.4);

        robot::SolveOptions opts;
        opts.use_priority = true;
        if (trial == 0) {
            // All non-priority
            for (auto& p : inst.points) p.priority = false;
            opts.priority_mode = robot::PriorityMode::Manual;
        } else if (trial == 1) {
            // All priority
            for (auto& p : inst.points) p.priority = true;
            opts.priority_mode = robot::PriorityMode::Manual;
        } else if (trial % 3 == 0) {
            opts.priority_mode = robot::PriorityMode::Threshold;
            opts.weight_threshold = 12.0;
        } else if (trial % 3 == 1) {
            opts.priority_mode = robot::PriorityMode::Both;
            opts.weight_threshold = 15.0;
        } else {
            opts.priority_mode = robot::PriorityMode::Manual;
        }

        const auto flags = robot::effective_priority_flags(inst, opts.priority_mode, opts.weight_threshold);
        const int prio_count = static_cast<int>(std::count(flags.begin(), flags.end(), true));

        const auto bf = robot::solve_brute_force(inst, opts);
        const auto bt = robot::solve_backtracking(inst, opts, true);
        const auto dp = robot::solve_bitmask_dp(inst, opts);
        const auto g2 = robot::solve_multi_greedy_2opt(inst, opts);

        const double tol = 1e-8 * (1.0 + bf.energy);
        CHECK(bf.respects_priority);
        CHECK(bt.respects_priority);
        CHECK(dp.respects_priority);
        CHECK(g2.respects_priority);
        CHECK(std::abs(bt.energy - bf.energy) <= tol);
        CHECK(std::abs(dp.energy - bf.energy) <= tol);
        CHECK(g2.energy >= bf.energy - tol);
        CHECK(is_2opt_local_optimum(inst, g2.route, prio_count));

        // Priority constraint must never beat unconstrained optimum.
        const auto dp_free = robot::solve_bitmask_dp(inst);
        CHECK(dp.energy >= dp_free.energy - tol);
    }
}

TEST_CASE("Two-phase BitmaskDP scales cleanly to N=24 (P=12, Q=12) and handles N=100 greedy+2opt") {
    std::mt19937 rng(777);
    auto inst24 = make_random_instance(24, rng, 15.0, 1.0, 10.0, 0.0);
    for (int i = 0; i < 12; ++i) {
        inst24.points[static_cast<std::size_t>(i)].priority = true;
    }

    robot::SolveOptions opts;
    opts.use_priority = true;
    opts.priority_mode = robot::PriorityMode::Manual;

    const auto dp = robot::solve_bitmask_dp(inst24, opts);
    const auto g2 = robot::solve_multi_greedy_2opt(inst24, opts);
    CHECK(dp.is_exact);
    CHECK(dp.respects_priority);
    CHECK(g2.respects_priority);
    CHECK(g2.energy >= dp.energy - 1e-7 * (1.0 + dp.energy));

    // Also verify N=100 MultiGreedy + 2-opt terminates fast and reaches a true 2-opt optimum.
    const auto inst100 = make_random_instance(100, rng, 20.0, 1.0, 20.0, 0.0);
    const auto g100 = robot::solve_multi_greedy_2opt(inst100);
    CHECK(g100.route.size() == 100);
    CHECK(is_2opt_local_optimum(inst100, g100.route, 0));
}

TEST_CASE("Exact solver guards throw for oversized inputs") {
    std::mt19937 rng(123);
    const auto inst13 = make_random_instance(13, rng, 10.0, 1.0, 5.0);
    const auto inst17 = make_random_instance(17, rng, 10.0, 1.0, 5.0);
    CHECK_THROWS_AS(robot::solve_brute_force(inst13), std::invalid_argument);
    CHECK_THROWS_AS(robot::solve_backtracking(inst17), std::invalid_argument);
    CHECK_THROWS_AS(robot::solve_bitmask_dp(inst17, {}, 1024ull), std::invalid_argument);
}

TEST_CASE("Energy reference prefers feasible exact results and never divides by zero") {
    robot::EnergyReference ref;
    CHECK_FALSE(ref.gap_percent(0.0).has_value());
    robot::SolveResult result;
    result.energy = 110.0;
    ref.consider(result);
    CHECK_FALSE(ref.exact);
    CHECK(ref.gap_percent(110.0).value() == doctest::Approx(0.0));
    result.energy = 100.0;
    result.is_exact = true;
    ref.consider(result);
    result.energy = 80.0;
    result.is_exact = false;
    ref.consider(result);
    result.is_exact = true;
    result.respects_priority = false;
    ref.consider(result);
    CHECK(ref.exact);
    CHECK(ref.gap_percent(110.0).value() == doctest::Approx(10.0));
    result.respects_priority = true;
    result.energy = 0.0;
    ref.consider(result);
    CHECK_FALSE(ref.gap_percent(0.0).has_value());
}

TEST_CASE("Extreme CSV scenes have feasible, independently checked solutions") {
    for (const char* name : {"coincident", "zero_weights", "zero_energy", "all_priority", "weight_contrast"}) {
        CAPTURE(name);
        const auto inst = robot::load_csv(std::string(ROBOT_SOURCE_DIR) + "/data/extreme_cases/" + name + ".csv");
        const auto flags = robot::effective_priority_flags(inst, robot::PriorityMode::Manual);
        for (bool priority : {false, true}) {
            CAPTURE(priority);
            robot::SolveOptions opts;
            opts.use_priority = priority;
            const auto exact = robot::solve_brute_force(inst, opts);
            const auto verify = [&](const robot::SolveResult& r) {
                CAPTURE(r.algorithm);
                REQUIRE(r.route.size() == inst.points.size());
                CHECK(std::isfinite(r.energy));
                CHECK(r.energy == doctest::Approx(robot::compute_energy(inst, r.route)).epsilon(1e-10));
                CHECK(r.respects_priority);
                if (priority) CHECK(robot::satisfies_priority_constraint(r.route, flags));
                if (r.is_exact) CHECK(r.energy == doctest::Approx(exact.energy).epsilon(1e-10));
                CHECK(r.energy >= exact.energy - 1e-10 * (1 + exact.energy));
                if (inst.description == "zero_energy") CHECK(r.energy == 0.0);
                for (const auto& p : r.convergence) CHECK(std::isfinite(p.best_energy));
            };
            verify(exact);
            verify(robot::solve_bitmask_dp(inst, opts));
            verify(robot::solve_backtracking(inst, opts));
            verify(robot::solve_backtracking(inst, opts, true));
            verify(robot::solve_multi_greedy_2opt(inst, opts));
            robot::SAOptions sa;
            sa.iterations = 400;
            verify(robot::solve_simulated_annealing(inst, opts, sa));
            robot::GAOptions ga;
            ga.population_size = 12;
            ga.generations = 5;
            for (const bool local_search : {false, true}) {
                ga.memetic_local_search = local_search;
                verify(robot::solve_genetic_algorithm(inst, opts, ga));
            }
        }
    }
}
