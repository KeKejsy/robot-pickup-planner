#include "core/benchmark.hpp"
#include "core/comparisons.hpp"
#include "core/convergence.hpp"
#include "core/bitmask_dp.hpp"
#include "core/exact_solver.hpp"
#include "core/heuristic.hpp"
#include "core/metaheuristic.hpp"
#include "core/problem.hpp"
#include "core/input.hpp"
#include "core/resources.hpp"
#include "core/solver_types.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

void print_usage() {
    std::cout
        << "robot_cli (Stage 3 core + metaheuristic solvers)\n"
        << "Usage: robot_cli [options]\n"
        << "  -i, --input <path.csv>          Input CSV file (default: data/small_n10/sample_demo.csv)\n"
        << "  -s, --solver <name>             all | brute | backtrack | backtrack_warm | dp | nn |\n"
        << "                                  heaviest_last | weighted_nn | insertion | greedy_2opt |\n"
        << "                                  sa | ga | ga_plain\n"
        << "  -p, --priority <mode>           none | manual | threshold | both (default: none)\n"
        << "  -t, --threshold <value>         Nonnegative weight threshold for threshold/both mode\n"
        << "      --w-base <value>            Override robot base weight W_base\n"
        << "      --seed <uint32>             Random seed for SA/GA (default: 42)\n"
        << "      --sa-iters <int>            SA iterations (1..1000000000, default: 120000)\n"
        << "      --sa-restarts <int>         SA restarts (1..1000000, default: 3)\n"
        << "      --ga-pop <int>              GA population (1..100000, min effective 8, default: 64)\n"
        << "      --ga-gens <int>             GA generations (1..1000000, default: 150)\n"
        << "      --ga-ls-budget <int>        GA local search passes (0..1000000, default: 12)\n"
        << "      --export-convergence <csv>  Export convergence curves of SA/GA to CSV\n"
        << "      --run-experiments <dir>     Run full Stage 5 controlled experiment suite into <dir>\n"
        << "      --run-comparisons <dir>     Multi-seed, time, priority and ablation studies\n"
        << "      --print-route               Print full visited point IDs for each solver\n"
        << "  -h, --help                      Show this help\n";
}

std::string format_route_ids(const robot::ProblemInstance& inst, const std::vector<int>& route) {
    std::string out = "O";
    for (int idx : route) {
        out += " -> " + std::to_string(inst.points[static_cast<std::size_t>(idx)].id);
    }
    out += " -> O";
    return out;
}

void print_result_row(
    const robot::ProblemInstance& inst,
    const robot::SolveResult& res,
    const robot::EnergyReference& reference,
    bool show_route
) {
    const auto gap = reference.gap_percent(res.energy);
    std::cout << std::left << std::setw(38) << res.algorithm
              << std::right << std::fixed << std::setprecision(4)
              << std::setw(14) << res.energy
              << std::setprecision(3);
    if (gap) std::cout << std::setw(10) << *gap << '%';
    else std::cout << std::setw(11) << "--";
    std::cout << std::setw(11) << res.elapsed_ms
              << std::setw(14) << res.states_explored
              << std::setw(12) << res.states_pruned
              << "  " << (res.is_exact ? "exact" : "heur")
              << "  " << (res.respects_priority ? "OK" : "VIOL")
              << '\n';
    if (show_route) {
        std::cout << "    route: " << format_route_ids(inst, res.route) << '\n';
    }
}

} // namespace

int main(int argc, char* argv[]) {
    std::string input_path;
    std::string solver = "all";
    std::string prio_str = "none";
    double threshold = 0.0;
    bool override_wbase = false;
    double w_base_val = 10.0;
    bool show_route = false;
    std::string convergence_csv;
    std::string experiments_dir;
    std::string comparisons_dir;

    robot::SAOptions sa_opts;
    robot::GAOptions ga_opts;

    try {
        for (int i = 1; i < argc; ++i) {
            const std::string arg = argv[i];
            if ((arg == "--input" || arg == "-i") && i + 1 < argc) {
                input_path = argv[++i];
                if (input_path.empty()) throw std::invalid_argument("Empty --input path");
            } else if ((arg == "--solver" || arg == "-s") && i + 1 < argc) {
                solver = argv[++i];
            } else if ((arg == "--priority" || arg == "-p") && i + 1 < argc) {
                prio_str = argv[++i];
            } else if ((arg == "--threshold" || arg == "-t") && i + 1 < argc) {
                threshold = robot::parse_number<double>(argv[++i], arg, 0.0);
            } else if (arg == "--w-base" && i + 1 < argc) {
                override_wbase = true;
                w_base_val = robot::parse_number<double>(argv[++i], arg, 0.0);
            } else if (arg == "--seed" && i + 1 < argc) {
                const auto seed = robot::parse_number<std::uint32_t>(argv[++i], arg);
                sa_opts.seed = seed;
                ga_opts.seed = seed;
            } else if (arg == "--sa-iters" && i + 1 < argc) {
                sa_opts.iterations = robot::parse_number<int>(argv[++i], arg, 1, 1000000000);
            } else if (arg == "--sa-restarts" && i + 1 < argc) {
                sa_opts.restarts = robot::parse_number<int>(argv[++i], arg, 1, 1000000);
            } else if (arg == "--ga-pop" && i + 1 < argc) {
                ga_opts.population_size = robot::parse_number<int>(argv[++i], arg, 1, 100000);
            } else if (arg == "--ga-gens" && i + 1 < argc) {
                ga_opts.generations = robot::parse_number<int>(argv[++i], arg, 1, 1000000);
            } else if (arg == "--ga-ls-budget" && i + 1 < argc) {
                ga_opts.local_search_budget = robot::parse_number<int>(argv[++i], arg, 0, 1000000);
            } else if (arg == "--export-convergence" && i + 1 < argc) {
                convergence_csv = argv[++i];
            } else if (arg == "--run-experiments" && i + 1 < argc) {
                experiments_dir = argv[++i];
                if (experiments_dir.empty()) throw std::invalid_argument("Empty --run-experiments path");
            } else if (arg == "--run-comparisons" && i + 1 < argc) {
                comparisons_dir = argv[++i];
                if (comparisons_dir.empty()) throw std::invalid_argument("Empty --run-comparisons path");
            } else if (arg == "--print-route") {
                show_route = true;
            } else if (arg == "--help" || arg == "-h") {
                print_usage();
                return 0;
            } else {
                std::cerr << "Unknown argument: " << arg << '\n';
                return 1;
            }
        }

        if (!comparisons_dir.empty()) {
            if (argc != 3) {
                throw std::invalid_argument("--run-comparisons uses fixed settings and takes only an output directory");
            }
            robot::run_comparisons(comparisons_dir);
            return 0;
        }
        if (!experiments_dir.empty()) {
            robot::run_all_experiments(experiments_dir, "data/priority_cases");
            return 0;
        }

        input_path = input_path.empty() ? robot::bundled_path("data/small_n10/sample_demo.csv")
                                        : robot::resolve_input(input_path);
        robot::ProblemInstance inst = robot::load_csv(input_path);
        if (override_wbase) {
            inst.w_base = w_base_val;
            robot::validate_energy_range(inst);
        }

        robot::SolveOptions opts;
        if (prio_str == "none") {
            opts.use_priority = false;
        } else if (prio_str == "manual") {
            opts.use_priority = true;
            opts.priority_mode = robot::PriorityMode::Manual;
        } else if (prio_str == "threshold") {
            opts.use_priority = true;
            opts.priority_mode = robot::PriorityMode::Threshold;
            opts.weight_threshold = threshold;
        } else if (prio_str == "both") {
            opts.use_priority = true;
            opts.priority_mode = robot::PriorityMode::Both;
            opts.weight_threshold = threshold;
        } else {
            std::cerr << "Invalid --priority mode: " << prio_str << '\n';
            return 1;
        }

        double total_weight = 0.0;
        for (const auto& p : inst.points) {
            total_weight += p.weight;
        }
        const auto flags = opts.use_priority
            ? robot::effective_priority_flags(inst, opts.priority_mode, opts.weight_threshold)
            : std::vector<bool>(inst.points.size(), false);
        const int prio_count = static_cast<int>(std::count(flags.begin(), flags.end(), true));

        std::cout << std::fixed << std::setprecision(4)
                  << "Input: " << input_path
                  << " | N=" << inst.points.size()
                  << " | W_base=" << inst.w_base
                  << " | TotalW=" << total_weight
                  << " | PriorityMode=" << prio_str
                  << " (P=" << prio_count << ")\n";

        std::vector<robot::SolveResult> results;
        const int n = static_cast<int>(inst.points.size());

        ga_opts.memetic_local_search = (solver != "ga_plain");
        auto run_one = [&](const std::string& name) {
            if (name == "brute") {
                results.push_back(robot::solve_brute_force(inst, opts));
            } else if (name == "backtrack") {
                results.push_back(robot::solve_backtracking(inst, opts, false));
            } else if (name == "backtrack_warm") {
                results.push_back(robot::solve_backtracking(inst, opts, true));
            } else if (name == "dp") {
                results.push_back(robot::solve_bitmask_dp(inst, opts));
            } else if (name == "nn") {
                results.push_back(robot::solve_greedy(inst, robot::GreedyStrategy::NearestNeighbor, opts));
                results.push_back(robot::solve_greedy_2opt(inst, robot::GreedyStrategy::NearestNeighbor, opts));
            } else if (name == "heaviest_last") {
                results.push_back(robot::solve_greedy(inst, robot::GreedyStrategy::HeaviestLast, opts));
                results.push_back(robot::solve_greedy_2opt(inst, robot::GreedyStrategy::HeaviestLast, opts));
            } else if (name == "weighted_nn") {
                results.push_back(robot::solve_greedy(inst, robot::GreedyStrategy::WeightedNearest, opts));
                results.push_back(robot::solve_greedy_2opt(inst, robot::GreedyStrategy::WeightedNearest, opts));
            } else if (name == "insertion") {
                results.push_back(robot::solve_greedy(inst, robot::GreedyStrategy::CheapestInsertion, opts));
                results.push_back(robot::solve_greedy_2opt(inst, robot::GreedyStrategy::CheapestInsertion, opts));
            } else if (name == "greedy_2opt") {
                results.push_back(robot::solve_multi_greedy_2opt(inst, opts));
            } else if (name == "sa") {
                results.push_back(robot::solve_simulated_annealing(inst, opts, sa_opts));
            } else if (name == "ga" || name == "ga_plain") {
                results.push_back(robot::solve_genetic_algorithm(inst, opts, ga_opts));
            } else {
                throw std::invalid_argument("Unknown solver: " + name);
            }
        };

        if (solver == "all") {
            if (n <= 10) {
                run_one("brute");
            }
            if (n <= 14) {
                run_one("backtrack");
                run_one("backtrack_warm");
            }
            if (robot::estimate_bitmask_dp_bytes(n, prio_count) <= 512ull * 1024ull * 1024ull) {
                run_one("dp");
            }
            run_one("nn");
            run_one("heaviest_last");
            run_one("weighted_nn");
            run_one("insertion");
            run_one("greedy_2opt");
            run_one("sa");
            run_one("ga");
        } else {
            run_one(solver);
        }

        robot::EnergyReference reference;
        for (const auto& result : results) reference.consider(result);
        std::cout << (reference.exact ? "Reference: exact optimum" : "Reference: best in this run (heuristic)");
        if (reference.energy) std::cout << " = " << *reference.energy;
        std::cout << '\n';
        std::cout << std::left << std::setw(38) << "Algorithm"
                  << std::right << std::setw(14) << "Energy"
                  << std::setw(11) << (reference.exact ? "Error" : "Gap")
                  << std::setw(11) << "Time(ms)"
                  << std::setw(14) << "Explored"
                  << std::setw(12) << "Pruned"
                  << "  Type  Prio\n"
                  << std::string(114, '-') << '\n';
        for (const auto& r : results) {
            print_result_row(inst, r, reference, show_route);
        }

        if (!convergence_csv.empty()) {
            std::vector<const robot::SolveResult*> curves;
            for (const auto& result : results) {
                if (!result.convergence.empty()) curves.push_back(&result);
            }
            const auto header = robot::convergence_header("cli", input_path, inst, opts, sa_opts, ga_opts);
            robot::export_convergence_csv(convergence_csv, header, curves);
            std::cout << "Exported convergence log to: " << convergence_csv << '\n';
        }
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "[robot_cli] Error: " << ex.what() << '\n';
        return 1;
    }
}
