#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include "doctest.h"

#include "core/problem.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

TEST_CASE("compute_energy matches hand calculation and captures direction asymmetry") {
    robot::ProblemInstance inst;
    inst.w_base = 10.0;
    inst.points = {
        {1, 3.0, 0.0, 2.0, false},
        {2, 3.0, 4.0, 8.0, false},
    };

    // Route [0, 1]: O(0,0)->P1(3,0) d=3 w=10; P1->P2(3,4) d=4 w=12; P2->O d=5 w=20.
    // Total = 3*10 + 4*12 + 5*20 = 30 + 48 + 100 = 178.
    CHECK(robot::compute_energy(inst, {0, 1}) == doctest::Approx(178.0));

    // Route [1, 0]: O->P2 d=5 w=10; P2->P1 d=4 w=18; P1->O d=3 w=20.
    // Total = 5*10 + 4*18 + 3*20 = 50 + 72 + 60 = 182.
    CHECK(robot::compute_energy(inst, {1, 0}) == doctest::Approx(182.0));
}

TEST_CASE("zero item weights degenerate to scaled Euclidean TSP") {
    robot::ProblemInstance inst;
    inst.w_base = 5.0;
    inst.points = {
        {1, 3.0, 0.0, 0.0, false},
        {2, 3.0, 4.0, 0.0, false},
    };
    const double tour_len = 3.0 + 4.0 + 5.0;
    CHECK(robot::compute_energy(inst, {0, 1}) == doctest::Approx(5.0 * tour_len));
    CHECK(robot::compute_energy(inst, {1, 0}) == doctest::Approx(5.0 * tour_len));
}

TEST_CASE("compute_energy rejects invalid permutations") {
    robot::ProblemInstance inst;
    inst.w_base = 10.0;
    inst.points = {
        {1, 1.0, 0.0, 1.0, false},
        {2, 0.0, 1.0, 1.0, false},
    };
    CHECK_THROWS_AS(robot::compute_energy(inst, {0}), std::invalid_argument);
    CHECK_THROWS_AS(robot::compute_energy(inst, {0, 0}), std::invalid_argument);
    CHECK_THROWS_AS(robot::compute_energy(inst, {0, 2}), std::invalid_argument);
}

TEST_CASE("priority flags and constraint validation") {
    robot::ProblemInstance inst;
    inst.points = {
        {1, 1.0, 0.0, 2.0, true},
        {2, 2.0, 0.0, 9.0, false},
        {3, 3.0, 0.0, 3.0, false},
    };
    const auto manual = robot::effective_priority_flags(inst, robot::PriorityMode::Manual, 5.0);
    CHECK(manual == std::vector<bool>({true, false, false}));

    const auto by_thresh = robot::effective_priority_flags(inst, robot::PriorityMode::Threshold, 5.0);
    CHECK(by_thresh == std::vector<bool>({false, true, false}));

    const auto both = robot::effective_priority_flags(inst, robot::PriorityMode::Both, 5.0);
    CHECK(both == std::vector<bool>({true, true, false}));
    CHECK(robot::satisfies_priority_constraint({1, 0, 2}, both));
    CHECK_FALSE(robot::satisfies_priority_constraint({0, 2, 1}, both));
}

TEST_CASE("CSV save and load roundtrip preserves metadata and points") {
    robot::ProblemInstance src;
    src.w_base = 12.5;
    src.description = "roundtrip_case";
    src.points = {
        {1, 2.5, -1.5, 4.2, false},
        {2, -3.0, 4.0, 8.5, true},
    };
    const std::filesystem::path tmp = std::filesystem::temp_directory_path() / "robot_stage1_test.csv";
    robot::save_csv(tmp.string(), src);
    const robot::ProblemInstance loaded = robot::load_csv(tmp.string());
    std::filesystem::remove(tmp);

    CHECK(loaded.w_base == doctest::Approx(12.5));
    CHECK(loaded.description == "roundtrip_case");
    REQUIRE(loaded.points.size() == 2);
    CHECK(loaded.points[0].id == 1);
    CHECK(loaded.points[1].priority == true);
    CHECK(loaded.points[1].weight == doctest::Approx(8.5));
}

TEST_CASE("CSV load rejects duplicate point IDs with line number context") {
    const std::filesystem::path tmp = std::filesystem::temp_directory_path() / "robot_dup_id_test.csv";
    {
        std::ofstream ofs(tmp);
        ofs << "id,x,y,weight,priority\n"
            << "1,1,1,1,0\n"
            << "1,2,1,2,0\n";
    }
    bool threw_with_hint = false;
    try {
        (void)robot::load_csv(tmp.string());
    } catch (const std::invalid_argument& ex) {
        const std::string msg = ex.what();
        threw_with_hint = (msg.find("duplicate") != std::string::npos) &&
                          (msg.find("line 3") != std::string::npos) &&
                          (msg.find("line 2") != std::string::npos);
    }
    std::filesystem::remove(tmp);
    CHECK(threw_with_hint);
}

TEST_CASE("CSV rejects empty scenes, trailing garbage, bad headers and invalid numbers") {
    const auto tmp = std::filesystem::temp_directory_path() / "robot_strict_fields.csv";
    for (const auto* text : {
        "", "id,x,y,weight\n", "id,y,x,weight\n1,0,1,2\n", "# W_base=15abc\n1,0,1,1\n",
        "1,1e250,0,1e200", "1z,0,1,2", "1,4x,1,2", "1,0,nan,2", "1,0,1,inf", "1,0,1,2kg",
        "1,0,1,-1", "1,0,1,2,0x", "1,0,1,2,2", "1,0,1,2,1,0", "1,0,1,2\n2,,1,3"
    }) {
        INFO(text);
        std::ofstream(tmp) << text;
        CHECK_THROWS_AS(robot::load_csv(tmp.string()), std::invalid_argument);
    }
    std::ofstream(tmp) << "# W_base=0\nid,x,y,weight\n1,-.5,+2,1e-3\n";
    const auto scene = robot::load_csv(tmp.string());
    REQUIRE(scene.points.size() == 1);
    CHECK(scene.points[0].weight == doctest::Approx(0.001));
    std::filesystem::remove(tmp);
}
