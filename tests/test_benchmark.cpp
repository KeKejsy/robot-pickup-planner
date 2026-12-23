#include "doctest.h"

#include "core/benchmark.hpp"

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
