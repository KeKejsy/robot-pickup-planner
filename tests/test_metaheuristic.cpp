#include "doctest.h"

#include "core/bitmask_dp.hpp"
#include "core/convergence.hpp"
#include "core/heuristic.hpp"
#include "core/metaheuristic.hpp"
#include "core/problem.hpp"
#include "core/solver_types.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <random>
#include <string>
#include <vector>

namespace {

robot::ProblemInstance make_inst(int n, std::mt19937& rng, double w_base = 10.0, double prio_prob = 0.0) {
    std::uniform_real_distribution<double> coord(-20.0, 20.0);
    std::uniform_real_distribution<double> weight(0.5, 25.0);
    std::bernoulli_distribution prio(prio_prob);

    robot::ProblemInstance inst;
    inst.w_base = w_base;
    inst.points.reserve(static_cast<std::size_t>(n));
    for (int i = 0; i < n; ++i) {
        inst.points.push_back({i + 1, coord(rng), coord(rng), weight(rng), prio(rng)});
    }
    return inst;
}

} // namespace

TEST_CASE("FastRouteState O(1) deltas match compute_energy exactly for 2-opt, Or-opt, and Swap") {
    std::mt19937 rng(314159);
    const auto inst = make_inst(18, rng, 7.5);
    const auto dm = robot::DistanceMatrix::build(inst);
    std::vector<double> weights;
    for (const auto& p : inst.points) weights.push_back(p.weight);

    std::vector<int> route(18);
    std::iota(route.begin(), route.end(), 0);
    std::shuffle(route.begin(), route.end(), rng);

    robot::FastRouteState st;
    st.init(dm, weights, inst.w_base, route);
    const double base_e = robot::compute_energy(inst, st.route);
    REQUIRE(std::abs(st.energy - base_e) <= 1e-8 * (1.0 + base_e));

    std::uniform_int_distribution<int> pos_dist(1, 18);
    std::uniform_int_distribution<int> op_dist(0, 2);
    std::uniform_int_distribution<int> len_dist(1, 4);

    for (int step = 0; step < 300; ++step) {
        const double before_e = robot::compute_energy(inst, st.route);
        const double tol = 1e-7 * (1.0 + before_e);
        const int op = op_dist(rng);

        if (op == 0) {
            int l = pos_dist(rng);
            int r = pos_dist(rng);
            if (l > r) std::swap(l, r);
            if (l == r) continue;

            const double pred_delta = st.delta_2opt(l, r);
            std::vector<int> copy = st.route;
            std::reverse(copy.begin() + (l - 1), copy.begin() + r);
            const double true_delta = robot::compute_energy(inst, copy) - before_e;
            CHECK(std::abs(pred_delta - true_delta) <= tol);

            st.apply_2opt(l, r);
            CHECK(std::abs(st.energy - robot::compute_energy(inst, st.route)) <= tol);
        } else if (op == 1) {
            const int blk_len = len_dist(rng);
            std::uniform_int_distribution<int> a_dist(1, 18 - blk_len + 1);
            const int a = a_dist(rng);
            const int b = a + blk_len - 1;
            std::uniform_int_distribution<int> after_dist(0, 18);
            const int after_pos = after_dist(rng);
            if (after_pos >= a - 1 && after_pos <= b) continue;

            const double pred_delta = st.delta_or_opt(a, b, after_pos);
            std::vector<int> copy = st.route;
            if (after_pos > b) {
                std::rotate(copy.begin() + (a - 1), copy.begin() + b, copy.begin() + after_pos);
            } else {
                const int c = after_pos + 1;
                std::rotate(copy.begin() + (c - 1), copy.begin() + (a - 1), copy.begin() + b);
            }
            const double true_delta = robot::compute_energy(inst, copy) - before_e;
            CHECK(std::abs(pred_delta - true_delta) <= tol);

            st.apply_or_opt(a, b, after_pos);
            CHECK(std::abs(st.energy - robot::compute_energy(inst, st.route)) <= tol);
        } else {
            int i = pos_dist(rng);
            int j = pos_dist(rng);
            if (i == j) continue;
            if (i > j) std::swap(i, j);

            const double pred_delta = st.delta_swap(i, j);
            std::vector<int> copy = st.route;
            std::swap(copy[static_cast<std::size_t>(i - 1)], copy[static_cast<std::size_t>(j - 1)]);
            const double true_delta = robot::compute_energy(inst, copy) - before_e;
            CHECK(std::abs(pred_delta - true_delta) <= tol);

            st.apply_swap(i, j);
            CHECK(std::abs(st.energy - robot::compute_energy(inst, st.route)) <= tol);
        }
    }
}

TEST_CASE("SA and Memetic GA handle edge cases, determinism, and priority constraints") {
    std::mt19937 rng(99);
    for (int n : {0, 1, 2, 12}) {
        const auto inst = make_inst(n, rng, 12.0, 0.35);
        for (bool use_prio : {false, true}) {
            robot::SolveOptions opts;
            opts.use_priority = use_prio;
            opts.priority_mode = robot::PriorityMode::Manual;

            robot::SAOptions sa_opts;
            sa_opts.seed = 42;
            sa_opts.iterations = 4000;
            sa_opts.restarts = 2;

            robot::GAOptions ga_opts;
            ga_opts.seed = 42;
            ga_opts.population_size = 24;
            ga_opts.generations = 25;
            ga_opts.local_search_budget = 6;

            const auto dp = robot::solve_bitmask_dp(inst, opts);
            const auto sa1 = robot::solve_simulated_annealing(inst, opts, sa_opts);
            const auto sa2 = robot::solve_simulated_annealing(inst, opts, sa_opts);
            const auto ga1 = robot::solve_genetic_algorithm(inst, opts, ga_opts);
            const auto ga2 = robot::solve_genetic_algorithm(inst, opts, ga_opts);

            CHECK(sa1.respects_priority);
            CHECK(ga1.respects_priority);
            CHECK(sa1.energy == doctest::Approx(sa2.energy).epsilon(1e-12));
            CHECK(ga1.energy == doctest::Approx(ga2.energy).epsilon(1e-12));

            const double tol = 1e-7 * (1.0 + dp.energy);
            CHECK(sa1.energy >= dp.energy - tol);
            CHECK(ga1.energy >= dp.energy - tol);
            if (n >= 2) {
                CHECK(!sa1.convergence.empty());
                CHECK(!ga1.convergence.empty());
                CHECK(sa1.convergence.back().best_energy <= sa1.convergence.front().best_energy + tol);
                CHECK(ga1.convergence.back().best_energy <= ga1.convergence.front().best_energy + tol);
            }
        }
    }
}

TEST_CASE("SA and Memetic GA do not regress vs MultiGreedy+2opt on N=200") {
    std::mt19937 rng(2026);
    const auto inst = make_inst(200, rng, 20.0, 0.25);

    robot::SolveOptions opts;
    opts.use_priority = false;
    const auto g2 = robot::solve_multi_greedy_2opt(inst, opts);

    robot::SAOptions sa_opts;
    sa_opts.seed = 42;
    sa_opts.iterations = 40000;
    sa_opts.restarts = 2;
    const auto sa = robot::solve_simulated_annealing(inst, opts, sa_opts);

    robot::GAOptions ga_opts;
    ga_opts.seed = 42;
    ga_opts.population_size = 32;
    ga_opts.generations = 40;
    ga_opts.local_search_budget = 6;
    const auto ga = robot::solve_genetic_algorithm(inst, opts, ga_opts);

    CHECK(sa.route.size() == 200);
    CHECK(ga.route.size() == 200);
    CHECK(sa.energy <= g2.energy + 1e-6);
    CHECK(ga.energy <= g2.energy + 1e-6);

    // Priority-constrained N=200 check
    opts.use_priority = true;
    const auto g2_p = robot::solve_multi_greedy_2opt(inst, opts);
    const auto sa_p = robot::solve_simulated_annealing(inst, opts, sa_opts);
    const auto ga_p = robot::solve_genetic_algorithm(inst, opts, ga_opts);
    CHECK(sa_p.respects_priority);
    CHECK(ga_p.respects_priority);
    CHECK(sa_p.energy <= g2_p.energy + 1e-6);
    CHECK(ga_p.energy <= g2_p.energy + 1e-6);
}

#ifdef ROBOT_SOURCE_DIR
TEST_CASE("Issue #1 regression: N=500 MemeticGA convergence log includes final polish") {
    const std::string csv_path = std::string(ROBOT_SOURCE_DIR) + "/data/large_n200_500/random_n500_seed42.csv";
    const auto inst = robot::load_csv(csv_path);

    for (bool use_prio : {false, true}) {
        robot::SolveOptions opts;
        opts.use_priority = use_prio;
        opts.priority_mode = robot::PriorityMode::Both;
        opts.weight_threshold = 8.0;

        robot::GAOptions ga_opts;
        ga_opts.seed = 42;
        ga_opts.population_size = 64;
        ga_opts.generations = 150;
        ga_opts.local_search_budget = 12;
        ga_opts.memetic_local_search = true;

        const auto ga = robot::solve_genetic_algorithm(inst, opts, ga_opts);
        REQUIRE(!ga.convergence.empty());
        CHECK(ga.convergence.back().best_energy == doctest::Approx(ga.energy).epsilon(1e-12));
        CHECK(ga.convergence.back().best_energy <= ga.convergence.front().best_energy + 1e-6);
        CHECK(ga.respects_priority);
    }
}
#endif

TEST_CASE("SA respects small iteration budgets even when more restarts are requested") {
    std::mt19937 rng(123);
    const auto inst = make_inst(8, rng);
    robot::SAOptions sa;
    sa.restarts = 10;
    for (int budget : {-1, 0, 2, 13}) {
        sa.iterations = budget;
        const auto effective = robot::effective_sa_options(sa);
        const auto result = robot::solve_simulated_annealing(inst, {}, sa);
        CHECK(effective.iterations == std::max(1, budget));
        CHECK(effective.restarts == std::clamp(budget, 1, 10));
        CHECK(result.states_explored == static_cast<std::uint64_t>(effective.iterations));
        REQUIRE(!result.convergence.empty());
        CHECK(result.convergence.back().iteration == result.states_explored);
    }
}

TEST_CASE("Convergence metadata captures effective budgets and remains stable after edits") {
    std::mt19937 rng(321);
    auto inst = make_inst(8, rng, 15);
    robot::SolveOptions opts{true, robot::PriorityMode::Both, 7.5};
    robot::SAOptions sa;
    sa.iterations = 2;
    sa.restarts = 9;
    robot::GAOptions ga;
    ga.seed = 17;
    ga.population_size = 1;
    ga.generations = 0;
    ga.local_search_budget = -1;
    ga.memetic_local_search = false;
    const auto result = robot::solve_genetic_algorithm(inst, opts, ga);
    const auto header = robot::convergence_header("gui", "demo.csv", inst, opts, sa, ga);

    inst.w_base = 20;
    opts.use_priority = false;
    ga.seed = 7;
    sa.iterations = 100;

    REQUIRE(!result.convergence.empty());
    CHECK(result.convergence.back().iteration == 1);
    CHECK(header.find("input=demo.csv, N=8, W_base=15, priority_mode=both, threshold=7.5") != std::string::npos);
    CHECK(header.find("sa_iters=2, sa_restarts=2") != std::string::npos);
    CHECK(header.find("ga_seed=17, ga_pop=8, ga_gens=1, ga_ls=0, ga_ls_budget=0") != std::string::npos);
    CHECK(header != robot::convergence_header("gui", "demo.csv", inst, opts, sa, ga));
}
