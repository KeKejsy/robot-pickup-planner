#include "core/benchmark.hpp"
#include "core/bitmask_dp.hpp"
#include "core/exact_solver.hpp"
#include "core/heuristic.hpp"
#include "core/metaheuristic.hpp"
#include "core/problem.hpp"
#include "core/solver_types.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <fstream>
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
        << "  -t, --threshold <value>         Weight threshold w0 for threshold/both mode\n"
        << "      --w-base <value>            Override robot base weight W_base\n"
        << "      --seed <uint32>             Random seed for SA/GA (default: 42)\n"
        << "      --sa-iters <int>            Total SA iterations (default: 120000)\n"
        << "      --sa-restarts <int>         Number of SA restarts (default: 3)\n"
        << "      --ga-pop <int>              GA population size (default: 64)\n"
        << "      --ga-gens <int>             GA generations (default: 150)\n"
        << "      --export-convergence <csv>  Export convergence curves of SA/GA to CSV\n"
        << "      --run-experiments <dir>     Run full Stage 5 controlled experiment suite into <dir>\n"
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
    double ref_energy,
    bool show_route
) {
    const double gap_pct =
        (ref_energy > 0.0) ? ((res.energy - ref_energy) / ref_energy * 100.0) : 0.0;
    std::cout << std::left << std::setw(38) << res.algorithm
              << std::right << std::fixed << std::setprecision(4)
              << std::setw(14) << res.energy
              << std::setprecision(3) << std::setw(10) << gap_pct << '%'
              << std::setw(11) << res.elapsed_ms
              << std::setw(14) << res.states_explored
              << std::setw(12) << res.states_pruned
              << "  " << (res.is_exact ? "exact" : "heur")
              << "  " << (res.respects_priority ? "OK" : "VIOL")
              << '\n';
    if (show_route) {
        std::cout << "    route: " << format_route_ids(inst, res.route) << '\n';
    }
}

void export_convergence_csv(
    const std::string& path,
    const std::string& input_path,
    const robot::ProblemInstance& inst,
    const std::string& prio_str,
    double threshold,
    const robot::SAOptions& sa_opts,
    const robot::GAOptions& ga_opts,
    const std::vector<robot::SolveResult>& results
) {
    std::ofstream ofs(path);
    if (!ofs.is_open()) {
        throw std::runtime_error("Failed to open convergence CSV for writing: " + path);
    }
    ofs << "# input=" << input_path
        << ", N=" << inst.points.size()
        << ", W_base=" << inst.w_base
        << ", priority_mode=" << prio_str
        << ", threshold=" << threshold << '\n';
    ofs << "# sa_seed=" << sa_opts.seed
        << ", sa_iters=" << sa_opts.iterations
        << ", sa_restarts=" << sa_opts.restarts
        << ", sa_polish=" << (sa_opts.polish_best ? 1 : 0) << '\n';
    ofs << "# ga_seed=" << ga_opts.seed
        << ", ga_pop=" << ga_opts.population_size
        << ", ga_gens=" << ga_opts.generations
        << ", ga_ls_budget=" << ga_opts.local_search_budget
        << ", ga_ls_prob=" << ga_opts.local_search_prob << '\n';
    ofs << "algorithm,iteration,elapsed_ms,current_energy,best_energy\n";
    ofs << std::fixed << std::setprecision(6);
    for (const auto& r : results) {
        for (const auto& pt : r.convergence) {
            ofs << '"' << r.algorithm << "\","
                << pt.iteration << ','
                << pt.elapsed_ms << ','
                << pt.current_energy << ','
                << pt.best_energy << '\n';
        }
    }
}

} // namespace

int main(int argc, char* argv[]) {
    std::string input_path = "data/small_n10/sample_demo.csv";
    std::string solver = "all";
    std::string prio_str = "none";
    double threshold = 0.0;
    bool override_wbase = false;
    double w_base_val = 10.0;
    bool show_route = false;
    std::string convergence_csv;
    std::string experiments_dir;

    robot::SAOptions sa_opts;
    robot::GAOptions ga_opts;

    try {
        for (int i = 1; i < argc; ++i) {
            const std::string arg = argv[i];
            if ((arg == "--input" || arg == "-i") && i + 1 < argc) {
                input_path = argv[++i];
            } else if ((arg == "--solver" || arg == "-s") && i + 1 < argc) {
                solver = argv[++i];
            } else if ((arg == "--priority" || arg == "-p") && i + 1 < argc) {
                prio_str = argv[++i];
            } else if ((arg == "--threshold" || arg == "-t") && i + 1 < argc) {
                threshold = std::stod(argv[++i]);
                if (!std::isfinite(threshold)) {
                    throw std::invalid_argument("Invalid --threshold value: must be finite.");
                }
            } else if (arg == "--w-base" && i + 1 < argc) {
                override_wbase = true;
                w_base_val = std::stod(argv[++i]);
                if (!std::isfinite(w_base_val) || w_base_val < 0.0) {
                    throw std::invalid_argument(
                        "Invalid --w-base value: must be a finite non-negative number."
                    );
                }
            } else if (arg == "--seed" && i + 1 < argc) {
                const auto seed = static_cast<std::uint32_t>(std::stoul(argv[++i]));
                sa_opts.seed = seed;
                ga_opts.seed = seed;
            } else if (arg == "--sa-iters" && i + 1 < argc) {
                sa_opts.iterations = std::stoi(argv[++i]);
            } else if (arg == "--sa-restarts" && i + 1 < argc) {
                sa_opts.restarts = std::stoi(argv[++i]);
            } else if (arg == "--ga-pop" && i + 1 < argc) {
                ga_opts.population_size = std::stoi(argv[++i]);
            } else if (arg == "--ga-gens" && i + 1 < argc) {
                ga_opts.generations = std::stoi(argv[++i]);
            } else if (arg == "--export-convergence" && i + 1 < argc) {
                convergence_csv = argv[++i];
            } else if (arg == "--run-experiments" && i + 1 < argc) {
                experiments_dir = argv[++i];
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

        if (!experiments_dir.empty()) {
            robot::run_all_experiments(experiments_dir, "data/priority_cases");
            return 0;
        }

        robot::ProblemInstance inst = robot::load_csv(input_path);
        if (override_wbase) {
            inst.w_base = w_base_val;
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
            } else if (name == "ga") {
                robot::GAOptions mem = ga_opts;
                mem.memetic_local_search = true;
                results.push_back(robot::solve_genetic_algorithm(inst, opts, mem));
            } else if (name == "ga_plain") {
                robot::GAOptions plain = ga_opts;
                plain.memetic_local_search = false;
                results.push_back(robot::solve_genetic_algorithm(inst, opts, plain));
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

        double ref_energy = results.empty() ? 0.0 : results.front().energy;
        const bool has_exact = std::any_of(results.begin(), results.end(), [](const auto& x) {
            return x.is_exact;
        });
        for (const auto& r : results) {
            if (has_exact) {
                if (r.is_exact) {
                    ref_energy = std::min(ref_energy, r.energy);
                }
            } else {
                ref_energy = std::min(ref_energy, r.energy);
            }
        }

        std::cout << std::left << std::setw(38) << "Algorithm"
                  << std::right << std::setw(14) << "Energy"
                  << std::setw(11) << "Gap"
                  << std::setw(11) << "Time(ms)"
                  << std::setw(14) << "Explored"
                  << std::setw(12) << "Pruned"
                  << "  Type  Prio\n"
                  << std::string(114, '-') << '\n';
        for (const auto& r : results) {
            print_result_row(inst, r, ref_energy, show_route);
        }

        if (!convergence_csv.empty()) {
            export_convergence_csv(
                convergence_csv, input_path, inst, prio_str, threshold, sa_opts, ga_opts, results
            );
            std::cout << "Exported convergence log to: " << convergence_csv << '\n';
        }
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "[robot_cli] Error: " << ex.what() << '\n';
        return 1;
    }
}
