#include "core/benchmark.hpp"
#include "core/resources.hpp"

#include "core/bitmask_dp.hpp"
#include "core/exact_solver.hpp"
#include "core/heuristic.hpp"
#include "core/metaheuristic.hpp"
#include "core/solver_types.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <random>
#include <stdexcept>
#include <vector>

namespace robot {
namespace {

std::ofstream open_csv_out(const std::string& path) {
    const std::filesystem::path fspath(std::u8string(
        reinterpret_cast<const char8_t*>(path.data()),
        reinterpret_cast<const char8_t*>(path.data() + path.size())
    ));
    if (fspath.has_parent_path()) {
        std::filesystem::create_directories(fspath.parent_path());
    }
    std::ofstream ofs(fspath);
    if (!ofs.is_open()) {
        ofs.open(path);
    }
    if (!ofs.is_open()) {
        throw std::runtime_error("Failed to open output CSV: " + path);
    }
    return ofs;
}

std::vector<double> average_ranks(const std::vector<double>& vals) {
    const std::size_t n = vals.size();
    std::vector<std::size_t> order(n);
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
        return vals[a] < vals[b];
    });
    std::vector<double> ranks(n, 0.0);
    std::size_t i = 0;
    while (i < n) {
        std::size_t j = i;
        while (j + 1 < n && std::abs(vals[order[j + 1]] - vals[order[i]]) <= 1e-12) {
            ++j;
        }
        const double avg = 0.5 * static_cast<double>(i + j) + 1.0;
        for (std::size_t k = i; k <= j; ++k) {
            ranks[order[k]] = avg;
        }
        i = j + 1;
    }
    return ranks;
}

std::vector<bool> make_priority_mask(const ProblemInstance& inst, const std::string& prio_type, int k, std::mt19937& rng) {
    const int n = static_cast<int>(inst.points.size());
    std::vector<int> order(static_cast<std::size_t>(n));
    std::iota(order.begin(), order.end(), 0);

    if (prio_type == "heavy_top") {
        std::sort(order.begin(), order.end(), [&](int a, int b) {
            const double wa = inst.points[static_cast<std::size_t>(a)].weight;
            const double wb = inst.points[static_cast<std::size_t>(b)].weight;
            if (wa != wb) return wa > wb;
            return a < b;
        });
    } else if (prio_type == "light_bottom") {
        std::sort(order.begin(), order.end(), [&](int a, int b) {
            const double wa = inst.points[static_cast<std::size_t>(a)].weight;
            const double wb = inst.points[static_cast<std::size_t>(b)].weight;
            if (wa != wb) return wa < wb;
            return a < b;
        });
    } else {
        std::shuffle(order.begin(), order.end(), rng);
    }

    std::vector<bool> flags(static_cast<std::size_t>(n), false);
    for (int i = 0; i < std::min(k, n); ++i) {
        flags[static_cast<std::size_t>(order[static_cast<std::size_t>(i)])] = true;
    }
    return flags;
}

ProblemInstance with_priority_flags(ProblemInstance inst, const std::vector<bool>& flags) {
    for (std::size_t i = 0; i < inst.points.size(); ++i) {
        inst.points[i].priority = flags[i];
    }
    return inst;
}

ProblemInstance make_two_cluster_instance(double r_cluster, double w_heavy, double w_base) {
    ProblemInstance inst;
    inst.w_base = w_base;
    inst.description = "two_cluster_tradeoff";
    // Cluster A (right side, +r_cluster): 4 light items + 1 heavy item right in the middle
    const double dy_a[4] = {-1.2, -0.4, 0.4, 1.2};
    int id = 1;
    for (int i = 0; i < 4; ++i) {
        inst.points.push_back({id++, r_cluster + 0.3 * (i % 2), dy_a[i], 1.0, false});
    }
    // Heavy item sits inside Cluster A (index 4, id 5)
    inst.points.push_back({id++, r_cluster, 0.0, w_heavy, false});
    // Cluster B (opposite left side, -r_cluster): 5 light items
    const double dy_b[5] = {-1.6, -0.8, 0.0, 0.8, 1.6};
    for (int i = 0; i < 5; ++i) {
        inst.points.push_back({id++, -r_cluster - 0.3 * (i % 2), dy_b[i], 1.0, false});
    }
    return inst;
}

void run_exp_a_weight_order(const std::string& out_dir) {
    std::ofstream ofs = open_csv_out(out_dir + "/exp_a_weight_order.csv");
    ofs << "# experiment=A1_weight_order_correlation, n=16, trials_per_cell=15, base_seed=42\n";
    ofs << "dist,w_base_ratio,n,seed,algorithm,energy,gap_vs_opt_pct,spearman_rho,elapsed_ms\n";
    ofs << std::fixed << std::setprecision(6);

    const WeightDistribution dists[] = {
        WeightDistribution::Uniform,
        WeightDistribution::Skewed,
        WeightDistribution::Extreme,
    };
    const double ratios[] = {0.1, 1.0};
    const int trials = 15;

    SAOptions sa_opts;
    sa_opts.iterations = 40000;
    sa_opts.restarts = 2;
    sa_opts.record_convergence = false;

    for (WeightDistribution d : dists) {
        for (double ratio : ratios) {
            for (int t = 0; t < trials; ++t) {
                const std::uint32_t seed = 42u + static_cast<std::uint32_t>(t * 17 + static_cast<int>(d) * 1000 + static_cast<int>(ratio * 100));
                const ProblemInstance inst = generate_benchmark_instance(16, d, ratio, 20.0, seed);
                const SolveResult opt = solve_bitmask_dp(inst);
                sa_opts.seed = seed;

                std::vector<SolveResult> runs;
                runs.push_back(opt);
                runs.push_back(solve_greedy(inst, GreedyStrategy::NearestNeighbor));
                runs.push_back(solve_greedy_2opt(inst, GreedyStrategy::NearestNeighbor));
                runs.push_back(solve_greedy(inst, GreedyStrategy::HeaviestLast));
                runs.push_back(solve_greedy_2opt(inst, GreedyStrategy::HeaviestLast));
                runs.push_back(solve_greedy_2opt(inst, GreedyStrategy::WeightedNearest));
                runs.push_back(solve_greedy_2opt(inst, GreedyStrategy::CheapestInsertion));
                runs.push_back(solve_multi_greedy_2opt(inst));
                runs.push_back(solve_simulated_annealing(inst, {}, sa_opts));

                for (const auto& r : runs) {
                    const double gap = (opt.energy > 1e-12) ? ((r.energy - opt.energy) / opt.energy * 100.0) : 0.0;
                    const double rho = compute_spearman_weight_order(inst, r.route);
                    ofs << weight_distribution_name(d) << ','
                        << ratio << ",16," << seed << ",\"" << r.algorithm << "\","
                        << r.energy << ',' << gap << ',' << rho << ',' << r.elapsed_ms << '\n';
                }
            }
        }
    }
}

void run_exp_a_two_cluster_switch(const std::string& out_dir, const std::string& data_prio_dir) {
    std::ofstream ofs = open_csv_out(out_dir + "/exp_a_two_cluster_switch.csv");
    ofs << "# experiment=A2_two_cluster_heavy_timing, n=10, r_cluster=12.0, light_w=1.0, heavy_id=5\n";
    ofs << "w_base,w_heavy,heavy_pickup_pos,opt_energy,forced_first_energy,forced_last_energy,delta_first_vs_opt_pct,delta_last_vs_opt_pct,opt_route_ids\n";
    ofs << std::fixed << std::setprecision(6);

    const double w_bases[] = {5.0, 20.0, 60.0};
    const double w_heavies[] = {1.0, 2.0, 5.0, 10.0, 15.0, 25.0, 40.0, 60.0, 100.0};
    const double r_cluster = 12.0;

    for (double wb : w_bases) {
        for (double wh : w_heavies) {
            ProblemInstance inst = make_two_cluster_instance(r_cluster, wh, wb);
            const SolveResult opt = solve_bitmask_dp(inst);

            int heavy_pos = -1;
            std::string route_ids;
            for (std::size_t k = 0; k < opt.route.size(); ++k) {
                const int id = inst.points[static_cast<std::size_t>(opt.route[k])].id;
                if (k > 0) route_ids += '>';
                route_ids += std::to_string(id);
                if (opt.route[k] == 4) heavy_pos = static_cast<int>(k + 1);
            }

            // Force heavy item FIRST (priority = only heavy item)
            std::vector<bool> only_heavy(inst.points.size(), false);
            only_heavy[4] = true;
            SolveOptions opts_p;
            opts_p.use_priority = true;
            opts_p.priority_mode = PriorityMode::Manual;
            const SolveResult forced_first = solve_bitmask_dp(with_priority_flags(inst, only_heavy), opts_p);

            // Force heavy item LAST (priority = all light items)
            std::vector<bool> all_light(inst.points.size(), true);
            all_light[4] = false;
            const SolveResult forced_last = solve_bitmask_dp(with_priority_flags(inst, all_light), opts_p);

            const double df = (opt.energy > 1e-12) ? ((forced_first.energy - opt.energy) / opt.energy * 100.0) : 0.0;
            const double dl = (opt.energy > 1e-12) ? ((forced_last.energy - opt.energy) / opt.energy * 100.0) : 0.0;

            ofs << wb << ',' << wh << ',' << heavy_pos << ','
                << opt.energy << ',' << forced_first.energy << ',' << forced_last.energy << ','
                << df << ',' << dl << ",\"" << route_ids << "\"\n";
        }
    }

    if (!data_prio_dir.empty()) {
        // Save a compelling showcase instance where W_base=20, w_heavy=10 picks heavy item mid-tour.
        ProblemInstance demo = make_two_cluster_instance(r_cluster, 10.0, 20.0);
        demo.points[4].priority = true;
        demo.description = "two_cluster_heavy_mid_vs_prio";
        save_csv(data_prio_dir + "/heavy_mid_cluster_demo.csv", demo);
    }
}

void run_exp_b_priority_penalty(const std::string& out_dir, const std::string& data_prio_dir) {
    std::ofstream ofs = open_csv_out(out_dir + "/exp_b_priority_penalty.csv");
    ofs << "# experiment=B_price_of_priority, exact_n16_seeds=10, large_n100_sa_seeds=5\n";
    ofs << "n,solver,dist,w_base_ratio,prio_count,prio_fraction,prio_type,seed,free_energy,prio_energy,penalty_pct,free_rho,prio_rho\n";
    ofs << std::fixed << std::setprecision(6);

    const WeightDistribution dists[] = {
        WeightDistribution::Uniform,
        WeightDistribution::Skewed,
        WeightDistribution::Extreme,
    };
    const double ratios[] = {0.05, 0.2, 0.5, 1.0, 2.0};
    const int prio_counts_16[] = {2, 3, 5, 8};
    const std::string prio_types[] = {"heavy_top", "light_bottom", "random"};

    SolveOptions prio_opts;
    prio_opts.use_priority = true;
    prio_opts.priority_mode = PriorityMode::Manual;

    // Part 1: Exact BitmaskDP on N = 16 (10 seeds * 3 dists * 5 ratios * 4 P * 3 types = 1,800 rows)
    bool saved_showcase = false;
    for (WeightDistribution d : dists) {
        for (double ratio : ratios) {
            for (int t = 0; t < 10; ++t) {
                const std::uint32_t seed = 42u + static_cast<std::uint32_t>(t * 31 + static_cast<int>(d) * 500 + static_cast<int>(ratio * 100));
                const ProblemInstance base_inst = generate_benchmark_instance(16, d, ratio, 20.0, seed);
                const SolveResult free_res = solve_bitmask_dp(base_inst);
                const double free_rho = compute_spearman_weight_order(base_inst, free_res.route);

                for (int k : prio_counts_16) {
                    const double frac = static_cast<double>(k) / 16.0;
                    for (const std::string& ptype : prio_types) {
                        std::mt19937 mask_rng(seed + static_cast<std::uint32_t>(k * 101));
                        const auto flags = make_priority_mask(base_inst, ptype, k, mask_rng);
                        const ProblemInstance p_inst = with_priority_flags(base_inst, flags);
                        const SolveResult p_res = solve_bitmask_dp(p_inst, prio_opts);
                        const double p_rho = compute_spearman_weight_order(p_inst, p_res.route);
                        const double pen = (free_res.energy > 1e-12)
                            ? ((p_res.energy - free_res.energy) / free_res.energy * 100.0)
                            : 0.0;

                        if (!saved_showcase && !data_prio_dir.empty() &&
                            d == WeightDistribution::Skewed && std::abs(ratio - 0.2) < 1e-9 &&
                            t == 0 && k == 3 && ptype == "heavy_top") {
                            ProblemInstance sc = p_inst;
                            const std::string seed_str = std::to_string(seed);
                            sc.description = "skewed_n16_top3_heavy_priority_seed" + seed_str;
                            save_csv(data_prio_dir + "/heavy_priority_n16_seed" + seed_str + ".csv", sc);
                            saved_showcase = true;
                        }

                        ofs << 16 << ",BitmaskDP," << weight_distribution_name(d) << ','
                            << ratio << ',' << k << ',' << frac << ',' << ptype << ',' << seed << ','
                            << free_res.energy << ',' << p_res.energy << ',' << pen << ','
                            << free_rho << ',' << p_rho << '\n';
                    }
                }
            }
        }
    }

    // Part 2: Large-scale confirmation on N = 100 using SA (5 seeds)
    const double ratios_100[] = {0.1, 0.5, 1.0};
    const int prio_counts_100[] = {10, 20, 30, 50};
    SAOptions sa_opts;
    sa_opts.iterations = 80000;
    sa_opts.restarts = 2;
    sa_opts.record_convergence = false;

    for (double ratio : ratios_100) {
        for (int t = 0; t < 5; ++t) {
            const std::uint32_t seed = 9000u + static_cast<std::uint32_t>(t * 37 + static_cast<int>(ratio * 100));
            const ProblemInstance base_inst = generate_benchmark_instance(100, WeightDistribution::Skewed, ratio, 40.0, seed);
            sa_opts.seed = seed;
            const SolveResult free_res = solve_simulated_annealing(base_inst, {}, sa_opts);
            const double free_rho = compute_spearman_weight_order(base_inst, free_res.route);

            for (int k : prio_counts_100) {
                const double frac = static_cast<double>(k) / 100.0;
                for (const std::string& ptype : prio_types) {
                    std::mt19937 mask_rng(seed + static_cast<std::uint32_t>(k * 13));
                    const auto flags = make_priority_mask(base_inst, ptype, k, mask_rng);
                    const ProblemInstance p_inst = with_priority_flags(base_inst, flags);
                    const SolveResult p_res = solve_simulated_annealing(p_inst, prio_opts, sa_opts);
                    const double p_rho = compute_spearman_weight_order(p_inst, p_res.route);
                    const double pen = (free_res.energy > 1e-12)
                        ? ((p_res.energy - free_res.energy) / free_res.energy * 100.0)
                        : 0.0;

                    ofs << 100 << ",SimulatedAnnealing,skewed,"
                        << ratio << ',' << k << ',' << frac << ',' << ptype << ',' << seed << ','
                        << free_res.energy << ',' << p_res.energy << ',' << pen << ','
                        << free_rho << ',' << p_rho << '\n';
                }
            }
        }
    }
}

void run_exp_c_scaling(const std::string& out_dir) {
    std::ofstream ofs = open_csv_out(out_dir + "/exp_c_scaling.csv");
    ofs << "# experiment=C1_scaling_and_exactness, dist=uniform, w_base_ratio=0.15, sa_iters=120000, sa_restarts=3, ga_pop=64, ga_gens=150, ga_ls_budget=12\n";
    ofs << "n,seed,algorithm,energy,ref_energy,ref_is_exact,gap_pct,elapsed_ms,states_explored,states_pruned,dp_est_mib,spearman_rho\n";
    ofs << std::fixed << std::setprecision(6);

    struct ScaleCfg {
        int n;
        int seeds;
        double coord_range;
    };
    const ScaleCfg cfgs[] = {
        {6, 5, 15.0},
        {8, 5, 15.0},
        {10, 5, 15.0},
        {12, 3, 20.0},
        {14, 3, 20.0},
        {16, 3, 20.0},
        {18, 3, 20.0},
        {20, 3, 25.0},
        {50, 3, 35.0},
        {100, 3, 45.0},
        {200, 3, 50.0},
        {300, 3, 50.0},
        {500, 3, 50.0},
    };

    for (const auto& cfg : cfgs) {
        const double dp_mib = (cfg.n <= 22)
            ? static_cast<double>(estimate_bitmask_dp_bytes(cfg.n, 0)) / (1024.0 * 1024.0)
            : -1.0;

        for (int t = 0; t < cfg.seeds; ++t) {
            const std::uint32_t seed = 42u + static_cast<std::uint32_t>(t);
            const ProblemInstance inst = generate_benchmark_instance(
                cfg.n, WeightDistribution::Uniform, 0.15, cfg.coord_range, seed + static_cast<std::uint32_t>(cfg.n * 10)
            );

            SAOptions sa_opts;
            sa_opts.seed = seed;
            sa_opts.iterations = 120000;
            sa_opts.restarts = 3;
            sa_opts.record_convergence = false;

            GAOptions ga_opts;
            ga_opts.seed = seed;
            ga_opts.population_size = 64;
            ga_opts.generations = 150;
            ga_opts.local_search_budget = 12;
            ga_opts.memetic_local_search = true;
            ga_opts.record_convergence = false;

            std::vector<SolveResult> runs;
            if (cfg.n <= 10) {
                runs.push_back(solve_brute_force(inst));
                runs.push_back(solve_backtracking(inst, {}, false));
                runs.push_back(solve_backtracking(inst, {}, true));
            }
            if (cfg.n <= 20) {
                runs.push_back(solve_bitmask_dp(inst));
            }
            runs.push_back(solve_greedy(inst, GreedyStrategy::NearestNeighbor));
            runs.push_back(solve_greedy_2opt(inst, GreedyStrategy::NearestNeighbor));
            runs.push_back(solve_greedy(inst, GreedyStrategy::HeaviestLast));
            runs.push_back(solve_greedy_2opt(inst, GreedyStrategy::HeaviestLast));
            runs.push_back(solve_greedy_2opt(inst, GreedyStrategy::WeightedNearest));
            runs.push_back(solve_greedy_2opt(inst, GreedyStrategy::CheapestInsertion));
            runs.push_back(solve_multi_greedy_2opt(inst));
            runs.push_back(solve_simulated_annealing(inst, {}, sa_opts));
            runs.push_back(solve_genetic_algorithm(inst, {}, ga_opts));

            const bool has_exact = std::any_of(runs.begin(), runs.end(), [](const SolveResult& r) { return r.is_exact; });
            double ref_e = runs.front().energy;
            bool init_ref = false;
            for (const auto& r : runs) {
                if (has_exact && !r.is_exact) continue;
                if (!init_ref || r.energy < ref_e) {
                    ref_e = r.energy;
                    init_ref = true;
                }
            }

            for (const auto& r : runs) {
                const double gap = (ref_e > 1e-12) ? ((r.energy - ref_e) / ref_e * 100.0) : 0.0;
                const double rho = compute_spearman_weight_order(inst, r.route);
                ofs << cfg.n << ',' << seed << ",\"" << r.algorithm << "\","
                    << r.energy << ',' << ref_e << ',' << (has_exact ? 1 : 0) << ','
                    << gap << ',' << r.elapsed_ms << ','
                    << r.states_explored << ',' << r.states_pruned << ','
                    << dp_mib << ',' << rho << '\n';
            }
        }
        std::cout << "  [Exp C1] completed N=" << cfg.n << '\n';
    }
}

void run_exp_c_convergence(const std::string& out_dir) {
    std::ofstream ofs = open_csv_out(out_dir + "/exp_c_convergence.csv");
    ofs << "# experiment=C2_metaheuristic_convergence, seed=42, sa_iters=120000, sa_restarts=3, ga_pop=64, ga_gens=150, ga_ls_budget=12\n";
    ofs << "n,baseline_multi_greedy_2opt,algorithm,iteration,elapsed_ms,current_energy,best_energy\n";
    ofs << std::fixed << std::setprecision(6);

    const std::pair<int, std::string> cases[] = {
        {200, "data/large_n200_500/random_n200_seed42.csv"},
        {500, "data/large_n200_500/random_n500_seed42.csv"},
    };

    for (const auto& [n, path] : cases) {
        const ProblemInstance inst = load_csv(bundled_path(path));
        const SolveResult base = solve_multi_greedy_2opt(inst);

        SAOptions sa_opts;
        sa_opts.seed = 42;
        sa_opts.iterations = 120000;
        sa_opts.restarts = 3;
        sa_opts.record_convergence = true;
        const SolveResult sa = solve_simulated_annealing(inst, {}, sa_opts);

        GAOptions ga_mem;
        ga_mem.seed = 42;
        ga_mem.population_size = 64;
        ga_mem.generations = 150;
        ga_mem.local_search_budget = 12;
        ga_mem.memetic_local_search = true;
        ga_mem.record_convergence = true;
        const SolveResult mem = solve_genetic_algorithm(inst, {}, ga_mem);

        GAOptions ga_plain = ga_mem;
        ga_plain.memetic_local_search = false;
        const SolveResult plain = solve_genetic_algorithm(inst, {}, ga_plain);

        for (const SolveResult* r : {&sa, &mem, &plain}) {
            for (const auto& pt : r->convergence) {
                ofs << n << ',' << base.energy << ",\"" << r->algorithm << "\","
                    << pt.iteration << ',' << pt.elapsed_ms << ','
                    << pt.current_energy << ',' << pt.best_energy << '\n';
            }
        }
        std::cout << "  [Exp C2] completed N=" << n
                  << " (MG2=" << base.energy
                  << ", SA=" << sa.energy
                  << ", MemeticGA=" << mem.energy
                  << ", PlainGA=" << plain.energy << ")\n";
    }
}

} // namespace

const char* weight_distribution_name(WeightDistribution dist) noexcept {
    switch (dist) {
        case WeightDistribution::Uniform:
            return "uniform";
        case WeightDistribution::Skewed:
            return "skewed";
        case WeightDistribution::Extreme:
            return "extreme";
    }
    return "unknown";
}

double compute_spearman_weight_order(const ProblemInstance& inst, const std::vector<int>& route) {
    const std::size_t n = route.size();
    if (n < 2) {
        return 0.0;
    }
    std::vector<double> w(n);
    std::vector<double> ord(n);
    for (std::size_t k = 0; k < n; ++k) {
        w[k] = inst.points[static_cast<std::size_t>(route[k])].weight;
        ord[k] = static_cast<double>(k + 1);
    }
    const std::vector<double> rw = average_ranks(w);
    const std::vector<double> ro = average_ranks(ord);
    const double mean = 0.5 * static_cast<double>(n + 1);
    double num = 0.0, sw = 0.0, so = 0.0;
    for (std::size_t k = 0; k < n; ++k) {
        const double dw = rw[k] - mean;
        const double dord = ro[k] - mean;
        num += dw * dord;
        sw += dw * dw;
        so += dord * dord;
    }
    const double denom = std::sqrt(sw * so);
    return (denom > 1e-12) ? (num / denom) : 0.0;
}

ProblemInstance generate_benchmark_instance(
    int n,
    WeightDistribution dist,
    double w_base_ratio,
    double coord_range,
    std::uint32_t seed
) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> coord(-coord_range, coord_range);
    std::uniform_real_distribution<double> u01(0.0, 1.0);
    std::uniform_real_distribution<double> w_uni(1.0, 10.0);
    std::uniform_real_distribution<double> w_s_lo(1.0, 3.0);
    std::uniform_real_distribution<double> w_s_hi(15.0, 30.0);
    std::uniform_real_distribution<double> w_e_lo(1.0, 2.0);
    std::uniform_real_distribution<double> w_e_hi(30.0, 60.0);

    ProblemInstance inst;
    inst.description = std::string(weight_distribution_name(dist)) + "_n" + std::to_string(n) + "_s" + std::to_string(seed);
    inst.points.reserve(static_cast<std::size_t>(n));

    double total_w = 0.0;
    for (int i = 0; i < n; ++i) {
        double w = 1.0;
        switch (dist) {
            case WeightDistribution::Uniform:
                w = w_uni(rng);
                break;
            case WeightDistribution::Skewed:
                w = (u01(rng) < 0.8) ? w_s_lo(rng) : w_s_hi(rng);
                break;
            case WeightDistribution::Extreme:
                w = (u01(rng) < 0.8) ? w_e_lo(rng) : w_e_hi(rng);
                break;
        }
        w = std::round(w * 100.0) / 100.0;
        total_w += w;
        inst.points.push_back({
            i + 1,
            std::round(coord(rng) * 100.0) / 100.0,
            std::round(coord(rng) * 100.0) / 100.0,
            w,
            false,
        });
    }
    inst.w_base = std::round(w_base_ratio * total_w * 100.0) / 100.0;
    return inst;
}

ProblemInstance priority_variant(
    const ProblemInstance& base, const std::string& type, int count, std::uint32_t ranking_seed
) {
    if (count < 0 || static_cast<std::size_t>(count) > base.points.size() ||
        (type != "heavy_top" && type != "light_bottom" && type != "random")) {
        throw std::invalid_argument("Invalid priority group or count");
    }
    std::mt19937 rng(ranking_seed);
    return with_priority_flags(base, make_priority_mask(base, type, count, rng));
}

void run_all_experiments(const std::string& out_dir, const std::string& data_prio_dir) {
    std::cout << "[benchmark] Running Exp A1 (weight-order correlation)...\n";
    run_exp_a_weight_order(out_dir);
    std::cout << "[benchmark] Running Exp A2 (two-cluster heavy timing tradeoff)...\n";
    run_exp_a_two_cluster_switch(out_dir, data_prio_dir);
    std::cout << "[benchmark] Running Exp B (Price of Priority: exact N=16 + SA N=100)...\n";
    run_exp_b_priority_penalty(out_dir, data_prio_dir);
    std::cout << "[benchmark] Running Exp C1 (scaling & exactness N=6..500)...\n";
    run_exp_c_scaling(out_dir);
    std::cout << "[benchmark] Running Exp C2 (convergence SA vs GA vs MemeticGA)...\n";
    run_exp_c_convergence(out_dir);
    std::cout << "[benchmark] All Stage 5 experiments finished -> " << out_dir << '\n';
}

} // namespace robot
