#include "doctest.h"

#include "core/benchmark.hpp"
#include "core/comparisons.hpp"
#include "core/exact_solver.hpp"
#include "core/metaheuristic.hpp"

#include <algorithm>
#include <stdexcept>

#include <set>

TEST_CASE("compute_spearman_weight_order handles exact monotonic and tied rankings") {
    robot::ProblemInstance inst;
    inst.w_base = 5.0;
    inst.points = {
        {1, 1.0, 0.0, 2.0, false},
        {2, 2.0, 0.0, 5.0, false},
        {3, 3.0, 0.0, 9.0, false},
        {4, 4.0, 0.0, 14.0, false},
    };
    CHECK(robot::compute_spearman_weight_order(inst, {0, 1, 2, 3}) == doctest::Approx(1.0));
    CHECK(robot::compute_spearman_weight_order(inst, {3, 2, 1, 0}) == doctest::Approx(-1.0));

    // Constant weights yield zero correlation without NaN.
    for (auto& p : inst.points) p.weight = 3.0;
    CHECK(robot::compute_spearman_weight_order(inst, {0, 1, 2, 3}) == doctest::Approx(0.0));
}

TEST_CASE("generate_benchmark_instance is deterministic with unique IDs and valid weights") {
    const auto a = robot::generate_benchmark_instance(25, robot::WeightDistribution::Skewed, 0.5, 30.0, 42);
    const auto b = robot::generate_benchmark_instance(25, robot::WeightDistribution::Skewed, 0.5, 30.0, 42);
    REQUIRE(a.points.size() == 25);
    CHECK(a.w_base == doctest::Approx(b.w_base));

    std::set<int> ids;
    double sum_w = 0.0;
    for (std::size_t i = 0; i < a.points.size(); ++i) {
        CHECK(a.points[i].id == b.points[i].id);
        CHECK(a.points[i].weight == doctest::Approx(b.points[i].weight));
        CHECK(a.points[i].weight >= 0.0);
        ids.insert(a.points[i].id);
        sum_w += a.points[i].weight;
    }
    CHECK(ids.size() == 25);
    CHECK(a.w_base == doctest::Approx(0.5 * sum_w).epsilon(1e-2));
}

#ifdef ROBOT_SOURCE_DIR
TEST_CASE("Top-three priority example can be regenerated from its published seed") {
    const auto sample = robot::load_csv(
        std::string(ROBOT_SOURCE_DIR) + "/data/priority_cases/heavy_priority_n16_seed562.csv"
    );
    const auto expected = robot::generate_benchmark_instance(
        16, robot::WeightDistribution::Skewed, 0.2, 20.0, 562
    );
    REQUIRE(sample.points.size() == expected.points.size());
    CHECK(sample.w_base == doctest::Approx(expected.w_base));
    int priority_count = 0;
    for (std::size_t i = 0; i < sample.points.size(); ++i) {
        const auto& point = sample.points[i];
        CHECK(point.id == expected.points[i].id);
        CHECK(point.x == doctest::Approx(expected.points[i].x));
        CHECK(point.y == doctest::Approx(expected.points[i].y));
        CHECK(point.weight == doctest::Approx(expected.points[i].weight));
        if (point.priority) {
            ++priority_count;
            for (const auto& other : sample.points) {
                if (!other.priority) CHECK(point.weight >= other.weight);
            }
        }
    }
    CHECK(priority_count == 3);
}
#endif

TEST_CASE("Budget snapshots exclude late improvements, including same-generation polish") {
    robot::SolveResult r;
    r.convergence = {{0, 3.0, 100.0, 100.0}, {10, 9.0, 70.0, 70.0}, {10, 11.0, 50.0, 50.0}};
    r.energy = 50.0;
    r.elapsed_ms = 12.0;
    CHECK_FALSE(robot::best_by_deadline(r, 2.9));
    CHECK(robot::best_by_deadline(r, 3.0)->best_energy == 100.0);
    CHECK(robot::best_by_deadline(r, 10.5)->best_energy == 70.0);
    CHECK(robot::best_by_deadline(r, 11.0)->best_energy == 50.0);
    CHECK(robot::best_by_deadline(r, 12.0)->best_energy == 50.0);
    r.convergence.clear();
    CHECK_FALSE(robot::best_by_deadline(r, 11.99));
    CHECK(robot::best_by_deadline(r, 20.0)->elapsed_ms == 12.0);
}

TEST_CASE("Time-budget logging leaves SA search unchanged") {
    const auto inst = robot::generate_benchmark_instance(40, robot::WeightDistribution::Skewed, 0.2, 20, 52);
    robot::SAOptions opts;
    opts.iterations = 10000;
    const auto plain = robot::solve_simulated_annealing(inst, {}, opts);
    opts.record_improvements = true;
    const auto trace = robot::solve_simulated_annealing(inst, {}, opts);
    CHECK(trace.route == plain.route);
    CHECK(trace.energy == plain.energy);
    REQUIRE(!trace.convergence.empty());
    CHECK(trace.convergence.front().iteration == 0);
    CHECK(trace.convergence.back().best_energy == doctest::Approx(trace.energy));
    for (std::size_t i = 1; i < trace.convergence.size(); ++i) {
        CHECK(trace.convergence[i].elapsed_ms >= trace.convergence[i - 1].elapsed_ms);
        CHECK(trace.convergence[i].best_energy <= trace.convergence[i - 1].best_energy + 1e-7);
    }
}

TEST_CASE("Controlled priority variants change only a nested set of flags") {
    const auto base = robot::generate_benchmark_instance(16, robot::WeightDistribution::Skewed, 0.2, 20, 1000);
    for (const std::string type : {"random", "heavy_top", "light_bottom"}) {
        const auto small = robot::priority_variant(base, type, 3, 11000);
        const auto large = robot::priority_variant(base, type, 8, 11000);
        CHECK(base.w_base == large.w_base);
        int count = 0;
        for (std::size_t i = 0; i < base.points.size(); ++i) {
            const auto& p = large.points[i];
            CHECK(p.id == base.points[i].id);
            CHECK(p.x == base.points[i].x);
            CHECK(p.y == base.points[i].y);
            CHECK(p.weight == base.points[i].weight);
            CHECK_FALSE(base.points[i].priority);
            if (small.points[i].priority) CHECK(p.priority);
            if (!p.priority) continue;
            ++count;
            for (const auto& q : large.points) {
                if (q.priority) continue;
                if (type == "heavy_top") CHECK(p.weight >= q.weight);
                if (type == "light_bottom") CHECK(p.weight <= q.weight);
            }
        }
        CHECK(count == 8);
    }
    CHECK_THROWS_AS(robot::priority_variant(base, "bad", 3, 11), std::invalid_argument);
    CHECK_THROWS_AS(robot::priority_variant(base, "random", 17, 11), std::invalid_argument);
}

TEST_CASE("Unpruned and pruned DFS use the same search space and optimum") {
    const auto inst = robot::generate_benchmark_instance(8, robot::WeightDistribution::Skewed, 0.2, 20, 2000);
    const auto full = robot::solve_backtracking(inst, {}, false, false);
    const auto cold = robot::solve_backtracking(inst);
    const auto warm = robot::solve_backtracking(inst, {}, true);
    CHECK(full.states_pruned == 0);
    CHECK(full.states_explored == 109601); // sum of permutations of lengths 0 through 8
    CHECK(cold.states_explored < full.states_explored);
    CHECK(cold.energy == doctest::Approx(full.energy));
    CHECK(warm.energy == doctest::Approx(full.energy));
}
