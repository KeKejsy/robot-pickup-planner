#include "core/metaheuristic.hpp"
#include "core/heuristic.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <random>
#include <utility>
#include <vector>

namespace robot {
namespace {

using Clock = std::chrono::steady_clock;

double elapsed_ms_since(Clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

std::vector<double> extract_weights(const ProblemInstance& inst) {
    std::vector<double> w(inst.points.size(), 0.0);
    for (std::size_t i = 0; i < inst.points.size(); ++i) {
        w[i] = inst.points[i].weight;
    }
    return w;
}

std::vector<std::pair<int, int>> build_feasible_ranges(int n, int split_idx) {
    std::vector<std::pair<int, int>> ranges;
    if (split_idx > 0 && split_idx < n) {
        if (split_idx >= 2) {
            ranges.emplace_back(1, split_idx);
        }
        if (n - split_idx >= 2) {
            ranges.emplace_back(split_idx + 1, n);
        }
    } else if (n >= 2) {
        ranges.emplace_back(1, n);
    }
    return ranges;
}

// First-improvement bounded polish using exact O(1) 2-opt and single-node Relocate moves.
std::uint64_t polish_local_search(
    FastRouteState& state,
    const std::vector<std::pair<int, int>>& ranges,
    int max_passes,
    std::mt19937* rng = nullptr
) {
    if (ranges.empty() || max_passes <= 0) {
        return 0;
    }
    std::uint64_t accepted = 0;
    const int n = static_cast<int>(state.route.size());

    // When N is large and a pass budget is small, sample candidate starts randomly
    // for unbiased fast education; otherwise run full deterministic scan.
    const bool sample_mode = (rng != nullptr && n > 160 && max_passes <= 16);

    for (int pass = 0; pass < max_passes; ++pass) {
        bool improved = false;

        if (sample_mode) {
            const int trials = std::min(n * 8, 2400);
            std::uniform_int_distribution<std::size_t> range_pick(0, ranges.size() - 1);
            std::uniform_int_distribution<int> op_pick(0, 2);
            for (int t = 0; t < trials; ++t) {
                const auto [lo, hi] = ranges[range_pick(*rng)];
                const int len = hi - lo + 1;
                if (len < 2) continue;
                std::uniform_int_distribution<int> pos_dist(lo, hi);
                const int op = op_pick(*rng);
                if (op < 2) {
                    int l = pos_dist(*rng);
                    int r = pos_dist(*rng);
                    if (l == r) continue;
                    if (l > r) std::swap(l, r);
                    const double delta = state.delta_2opt(l, r);
                    if (delta < -1e-9 * (1.0 + state.energy)) {
                        state.apply_2opt(l, r);
                        ++accepted;
                        improved = true;
                    }
                } else {
                    const int a = pos_dist(*rng);
                    std::uniform_int_distribution<int> after_dist(lo - 1, hi);
                    const int after_pos = after_dist(*rng);
                    if (after_pos == a - 1 || after_pos == a) continue;
                    const double delta = state.delta_or_opt(a, a, after_pos);
                    if (delta < -1e-9 * (1.0 + state.energy)) {
                        state.apply_or_opt(a, a, after_pos);
                        ++accepted;
                        improved = true;
                    }
                }
            }
            if (!improved) {
                break;
            }
            continue;
        }

        // Full 2-opt scan (first-improvement per l).
        for (const auto& [lo, hi] : ranges) {
            for (int l = lo; l < hi; ++l) {
                for (int r = l + 1; r <= hi; ++r) {
                    const double delta = state.delta_2opt(l, r);
                    if (delta < -1e-9 * (1.0 + state.energy)) {
                        state.apply_2opt(l, r);
                        ++accepted;
                        improved = true;
                    }
                }
            }
        }

        // Single-node Relocate scan (great for moving heavy items late / light items early).
        for (const auto& [lo, hi] : ranges) {
            if (hi - lo + 1 > 220 && pass > 1) {
                continue;
            }
            for (int a = lo; a <= hi; ++a) {
                double best_delta = 0.0;
                int best_after = -1;
                for (int after_pos = lo - 1; after_pos <= hi; ++after_pos) {
                    if (after_pos == a - 1 || after_pos == a) continue;
                    const double delta = state.delta_or_opt(a, a, after_pos);
                    if (delta < best_delta - 1e-9 * (1.0 + state.energy)) {
                        best_delta = delta;
                        best_after = after_pos;
                    }
                }
                if (best_after != -1) {
                    state.apply_or_opt(a, a, best_after);
                    ++accepted;
                    improved = true;
                }
            }
        }

        if (!improved) {
            break;
        }
    }
    return accepted;
}

// Segment-preserving Order Crossover (OX) on [begin, end).
void ox_crossover_segment(
    const std::vector<int>& p1,
    const std::vector<int>& p2,
    int begin,
    int end,
    std::vector<int>& child,
    std::vector<std::uint8_t>& used_stamp,
    std::uint8_t stamp,
    std::mt19937& rng
) {
    const int len = end - begin;
    if (len <= 0) {
        return;
    }
    if (len == 1) {
        child[static_cast<std::size_t>(begin)] = p1[static_cast<std::size_t>(begin)];
        return;
    }
    std::uniform_int_distribution<int> dist(0, len - 1);
    int c1 = dist(rng);
    int c2 = dist(rng);
    if (c1 > c2) std::swap(c1, c2);

    for (int i = c1; i <= c2; ++i) {
        const int gene = p1[static_cast<std::size_t>(begin + i)];
        child[static_cast<std::size_t>(begin + i)] = gene;
        used_stamp[static_cast<std::size_t>(gene)] = stamp;
    }

    int write_pos = (c2 + 1) % len;
    for (int offset = 0; offset < len; ++offset) {
        const int idx = begin + ((c2 + 1 + offset) % len);
        const int gene = p2[static_cast<std::size_t>(idx)];
        if (used_stamp[static_cast<std::size_t>(gene)] != stamp) {
            child[static_cast<std::size_t>(begin + write_pos)] = gene;
            write_pos = (write_pos + 1) % len;
        }
    }
}

void random_feasible_mutation(
    std::vector<int>& route,
    const std::vector<std::pair<int, int>>& ranges,
    std::mt19937& rng
) {
    if (ranges.empty()) {
        return;
    }
    std::uniform_int_distribution<std::size_t> range_dist(0, ranges.size() - 1);
    const auto [lo, hi] = ranges[range_dist(rng)];
    const int seg_len = hi - lo + 1;
    if (seg_len < 2) {
        return;
    }

    std::uniform_int_distribution<int> op_dist(0, 2);
    std::uniform_int_distribution<int> idx_dist(lo - 1, hi - 1);
    const int op = op_dist(rng);
    if (op == 0) {
        // 2-opt segment reversal
        int l = idx_dist(rng);
        int r = idx_dist(rng);
        if (l > r) std::swap(l, r);
        if (l < r) {
            std::reverse(route.begin() + l, route.begin() + r + 1);
        }
    } else if (op == 1) {
        // Single-node relocate
        const int from = idx_dist(rng);
        const int to = idx_dist(rng);
        if (from == to) return;
        const int val = route[static_cast<std::size_t>(from)];
        if (from < to) {
            for (int k = from; k < to; ++k) {
                route[static_cast<std::size_t>(k)] = route[static_cast<std::size_t>(k + 1)];
            }
        } else {
            for (int k = from; k > to; --k) {
                route[static_cast<std::size_t>(k)] = route[static_cast<std::size_t>(k - 1)];
            }
        }
        route[static_cast<std::size_t>(to)] = val;
    } else {
        // Pairwise swap
        const int a = idx_dist(rng);
        const int b = idx_dist(rng);
        std::swap(route[static_cast<std::size_t>(a)], route[static_cast<std::size_t>(b)]);
    }
}

void perturb_route(
    std::vector<int>& route,
    const std::vector<std::pair<int, int>>& ranges,
    int kicks,
    std::mt19937& rng
) {
    for (int k = 0; k < kicks; ++k) {
        random_feasible_mutation(route, ranges, rng);
    }
}

std::vector<int> make_shuffled_route(
    const std::vector<int>& prio,
    const std::vector<int>& normal,
    std::mt19937& rng
) {
    std::vector<int> p = prio;
    std::vector<int> q = normal;
    std::shuffle(p.begin(), p.end(), rng);
    std::shuffle(q.begin(), q.end(), rng);
    p.insert(p.end(), q.begin(), q.end());
    return p;
}

double eval_route_fast(
    const DistanceMatrix& dm,
    const std::vector<double>& weights,
    double w_base,
    const std::vector<int>& route
) noexcept {
    double carried = w_base;
    double total = 0.0;
    int prev = dm.origin();
    for (int u : route) {
        total += dm.at(prev, u) * carried;
        carried += weights[static_cast<std::size_t>(u)];
        prev = u;
    }
    total += dm.at(prev, dm.origin()) * carried;
    return total;
}

} // namespace

// ---------------------------------------------------------------------------
// FastRouteState: Exact O(1) delta formulas
// ---------------------------------------------------------------------------

void FastRouteState::init(
    const DistanceMatrix& dist_mat,
    const std::vector<double>& item_weights,
    double base_weight,
    const std::vector<int>& initial_route
) {
    dm = &dist_mat;
    weights = &item_weights;
    w_base = base_weight;
    route = initial_route;
    const std::size_t n = route.size();
    v.resize(n + 2);
    carried.resize(n + 1);
    pref_dist.resize(n + 2);
    pref_ed.resize(n + 2);

    v[0] = dm->origin();
    for (std::size_t i = 0; i < n; ++i) {
        v[i + 1] = route[i];
    }
    v[n + 1] = dm->origin();
    carried[0] = w_base;
    pref_dist[0] = 0.0;
    pref_ed[0] = 0.0;
    rebuild_from(0);
}

void FastRouteState::rebuild_from(std::size_t start_k) {
    const std::size_t n = route.size();
    for (std::size_t k = start_k; k <= n; ++k) {
        const double d = dm->at(v[k], v[k + 1]);
        pref_dist[k + 1] = pref_dist[k] + d;
        pref_ed[k + 1] = pref_ed[k] + carried[k] * d;
        if (k < n) {
            carried[k + 1] = carried[k] + (*weights)[static_cast<std::size_t>(v[k + 1])];
        }
    }
    energy = pref_ed[n + 1];
}

double FastRouteState::delta_2opt(int l, int r) const noexcept {
    if (l >= r) {
        return 0.0;
    }
    const double w_before = carried[static_cast<std::size_t>(l - 1)];
    const double w_after = carried[static_cast<std::size_t>(r)];
    const double internal_dist = pref_dist[static_cast<std::size_t>(r)] - pref_dist[static_cast<std::size_t>(l)];
    const double internal_ed_old = pref_ed[static_cast<std::size_t>(r)] - pref_ed[static_cast<std::size_t>(l)];
    const double internal_ed_new = (w_before + w_after) * internal_dist - internal_ed_old;

    const double old_cost =
        dm->at(v[static_cast<std::size_t>(l - 1)], v[static_cast<std::size_t>(l)]) * w_before +
        internal_ed_old +
        dm->at(v[static_cast<std::size_t>(r)], v[static_cast<std::size_t>(r + 1)]) * w_after;

    const double new_cost =
        dm->at(v[static_cast<std::size_t>(l - 1)], v[static_cast<std::size_t>(r)]) * w_before +
        internal_ed_new +
        dm->at(v[static_cast<std::size_t>(l)], v[static_cast<std::size_t>(r + 1)]) * w_after;

    return new_cost - old_cost;
}

void FastRouteState::apply_2opt(int l, int r) {
    if (l >= r) {
        return;
    }
    std::reverse(route.begin() + (l - 1), route.begin() + r);
    std::reverse(v.begin() + l, v.begin() + r + 1);
    rebuild_from(static_cast<std::size_t>(l - 1));
}

double FastRouteState::delta_or_opt(int a, int b, int after_pos) const noexcept {
    // No-op if placing block right back where it already sits or inside itself.
    if (a > b || (after_pos >= a - 1 && after_pos <= b)) {
        return 0.0;
    }

    const double w_before_b = carried[static_cast<std::size_t>(a - 1)];
    const double w_b = carried[static_cast<std::size_t>(b)] - w_before_b;
    const double internal_dist_b = pref_dist[static_cast<std::size_t>(b)] - pref_dist[static_cast<std::size_t>(a)];

    if (after_pos > b) {
        // Move block B=[a,b] forward past M=[b+1, c] where c = after_pos.
        const int c = after_pos;
        const double w_m = carried[static_cast<std::size_t>(c)] - carried[static_cast<std::size_t>(b)];
        const double internal_dist_m =
            pref_dist[static_cast<std::size_t>(c)] - pref_dist[static_cast<std::size_t>(b + 1)];

        const double old_edges =
            dm->at(v[static_cast<std::size_t>(a - 1)], v[static_cast<std::size_t>(a)]) * w_before_b +
            dm->at(v[static_cast<std::size_t>(b)], v[static_cast<std::size_t>(b + 1)]) * carried[static_cast<std::size_t>(b)] +
            dm->at(v[static_cast<std::size_t>(c)], v[static_cast<std::size_t>(c + 1)]) * carried[static_cast<std::size_t>(c)];

        const double new_edges =
            dm->at(v[static_cast<std::size_t>(a - 1)], v[static_cast<std::size_t>(b + 1)]) * w_before_b +
            dm->at(v[static_cast<std::size_t>(c)], v[static_cast<std::size_t>(a)]) * (w_before_b + w_m) +
            dm->at(v[static_cast<std::size_t>(b)], v[static_cast<std::size_t>(c + 1)]) * carried[static_cast<std::size_t>(c)];

        return (new_edges - old_edges) + w_m * internal_dist_b - w_b * internal_dist_m;
    }

    // Move block B=[a,b] backward before M=[c, a-1] where c = after_pos + 1.
    const int c = after_pos + 1;
    const double w_before_c = carried[static_cast<std::size_t>(c - 1)];
    const double w_m = w_before_b - w_before_c;
    const double internal_dist_m =
        pref_dist[static_cast<std::size_t>(a - 1)] - pref_dist[static_cast<std::size_t>(c)];

    const double old_edges =
        dm->at(v[static_cast<std::size_t>(c - 1)], v[static_cast<std::size_t>(c)]) * w_before_c +
        dm->at(v[static_cast<std::size_t>(a - 1)], v[static_cast<std::size_t>(a)]) * w_before_b +
        dm->at(v[static_cast<std::size_t>(b)], v[static_cast<std::size_t>(b + 1)]) * carried[static_cast<std::size_t>(b)];

    const double new_edges =
        dm->at(v[static_cast<std::size_t>(c - 1)], v[static_cast<std::size_t>(a)]) * w_before_c +
        dm->at(v[static_cast<std::size_t>(b)], v[static_cast<std::size_t>(c)]) * (w_before_c + w_b) +
        dm->at(v[static_cast<std::size_t>(a - 1)], v[static_cast<std::size_t>(b + 1)]) * carried[static_cast<std::size_t>(b)];

    return (new_edges - old_edges) - w_m * internal_dist_b + w_b * internal_dist_m;
}

void FastRouteState::apply_or_opt(int a, int b, int after_pos) {
    if (a > b || (after_pos >= a - 1 && after_pos <= b)) {
        return;
    }
    int dirty_from = 0;
    if (after_pos > b) {
        std::rotate(route.begin() + (a - 1), route.begin() + b, route.begin() + after_pos);
        std::rotate(v.begin() + a, v.begin() + (b + 1), v.begin() + (after_pos + 1));
        dirty_from = a - 1;
    } else {
        const int c = after_pos + 1;
        std::rotate(route.begin() + (c - 1), route.begin() + (a - 1), route.begin() + b);
        std::rotate(v.begin() + c, v.begin() + a, v.begin() + (b + 1));
        dirty_from = c - 1;
    }
    rebuild_from(static_cast<std::size_t>(dirty_from));
}

double FastRouteState::delta_swap(int i, int j) const noexcept {
    if (i == j) {
        return 0.0;
    }
    if (i > j) {
        std::swap(i, j);
    }
    const double wi = (*weights)[static_cast<std::size_t>(v[static_cast<std::size_t>(i)])];
    const double wj = (*weights)[static_cast<std::size_t>(v[static_cast<std::size_t>(j)])];
    const double dw = wj - wi;

    if (j == i + 1) {
        const double w_prev = carried[static_cast<std::size_t>(i - 1)];
        const double w_mid_old = carried[static_cast<std::size_t>(i)];
        const double w_after = carried[static_cast<std::size_t>(j)];
        const double old_cost =
            dm->at(v[static_cast<std::size_t>(i - 1)], v[static_cast<std::size_t>(i)]) * w_prev +
            dm->at(v[static_cast<std::size_t>(i)], v[static_cast<std::size_t>(j)]) * w_mid_old +
            dm->at(v[static_cast<std::size_t>(j)], v[static_cast<std::size_t>(j + 1)]) * w_after;
        const double new_cost =
            dm->at(v[static_cast<std::size_t>(i - 1)], v[static_cast<std::size_t>(j)]) * w_prev +
            dm->at(v[static_cast<std::size_t>(j)], v[static_cast<std::size_t>(i)]) * (w_prev + wj) +
            dm->at(v[static_cast<std::size_t>(i)], v[static_cast<std::size_t>(j + 1)]) * w_after;
        return new_cost - old_cost;
    }

    const double w_im1 = carried[static_cast<std::size_t>(i - 1)];
    const double w_i = carried[static_cast<std::size_t>(i)];
    const double w_jm1 = carried[static_cast<std::size_t>(j - 1)];
    const double w_j = carried[static_cast<std::size_t>(j)];

    const double old_edges =
        dm->at(v[static_cast<std::size_t>(i - 1)], v[static_cast<std::size_t>(i)]) * w_im1 +
        dm->at(v[static_cast<std::size_t>(i)], v[static_cast<std::size_t>(i + 1)]) * w_i +
        dm->at(v[static_cast<std::size_t>(j - 1)], v[static_cast<std::size_t>(j)]) * w_jm1 +
        dm->at(v[static_cast<std::size_t>(j)], v[static_cast<std::size_t>(j + 1)]) * w_j;

    const double new_edges =
        dm->at(v[static_cast<std::size_t>(i - 1)], v[static_cast<std::size_t>(j)]) * w_im1 +
        dm->at(v[static_cast<std::size_t>(j)], v[static_cast<std::size_t>(i + 1)]) * (w_i + dw) +
        dm->at(v[static_cast<std::size_t>(j - 1)], v[static_cast<std::size_t>(i)]) * (w_jm1 + dw) +
        dm->at(v[static_cast<std::size_t>(i)], v[static_cast<std::size_t>(j + 1)]) * w_j;

    const double internal_dist_m =
        pref_dist[static_cast<std::size_t>(j - 1)] - pref_dist[static_cast<std::size_t>(i + 1)];
    return (new_edges - old_edges) + dw * internal_dist_m;
}

void FastRouteState::apply_swap(int i, int j) {
    if (i == j) {
        return;
    }
    if (i > j) {
        std::swap(i, j);
    }
    std::swap(route[static_cast<std::size_t>(i - 1)], route[static_cast<std::size_t>(j - 1)]);
    std::swap(v[static_cast<std::size_t>(i)], v[static_cast<std::size_t>(j)]);
    rebuild_from(static_cast<std::size_t>(i - 1));
}

// ---------------------------------------------------------------------------
// Simulated Annealing (SA)
// ---------------------------------------------------------------------------

SAOptions effective_sa_options(SAOptions options) noexcept {
    options.iterations = std::max(1, options.iterations);
    options.restarts = std::clamp(options.restarts, 1, options.iterations);
    return options;
}

GAOptions effective_ga_options(GAOptions options) noexcept {
    options.population_size = std::max(8, options.population_size);
    options.generations = std::max(1, options.generations);
    options.local_search_budget = std::max(0, options.local_search_budget);
    return options;
}

SolveResult solve_simulated_annealing(
    const ProblemInstance& inst,
    const SolveOptions& opts,
    const SAOptions& requested
) {
    const auto t0 = Clock::now();
    const auto sa_opts = effective_sa_options(requested);
    const int n = static_cast<int>(inst.points.size());

    SolveResult res;
    res.algorithm = opts.use_priority ? "SimulatedAnnealing (priority)" : "SimulatedAnnealing";
    if (n == 0) {
        res.elapsed_ms = elapsed_ms_since(t0);
        return res;
    }

    std::vector<bool> flags;
    std::vector<int> prio;
    std::vector<int> normal;
    partition_points(inst, opts, flags, prio, normal);
    const int split_idx = static_cast<int>(prio.size());
    const auto ranges = build_feasible_ranges(n, split_idx);

    if (ranges.empty()) {
        res.route = prio;
        res.route.insert(res.route.end(), normal.begin(), normal.end());
        res.energy = compute_energy(inst, res.route);
        res.respects_priority = !opts.use_priority || satisfies_priority_constraint(res.route, flags);
        res.elapsed_ms = elapsed_ms_since(t0);
        return res;
    }

    const DistanceMatrix dm = DistanceMatrix::build(inst);
    const std::vector<double> weights = extract_weights(inst);
    std::mt19937 rng(sa_opts.seed);
    std::uniform_real_distribution<double> u01(0.0, 1.0);
    std::uniform_int_distribution<std::size_t> range_pick(0, ranges.size() - 1);

    const SolveResult seed_heur = solve_multi_greedy_2opt(inst, opts);
    std::vector<int> global_best_route = seed_heur.route;
    double global_best_energy = seed_heur.energy;

    const int restarts = sa_opts.restarts;
    const int total_iters = sa_opts.iterations;
    const int iters_per_restart = total_iters / restarts;

    // Helper to sample a random valid move inside feasible priority segments.
    enum class MoveType { TwoOpt, Relocate, OrOpt, Swap };
    struct SampledMove {
        MoveType type;
        int a = 0;
        int b = 0;
        int after_pos = 0;
    };
    auto sample_move = [&]() -> SampledMove {
        const auto [lo, hi] = ranges[range_pick(rng)];
        const int seg_len = hi - lo + 1;
        const double r = u01(rng);
        std::uniform_int_distribution<int> pos_dist(lo, hi);

        if (r < 0.45 || seg_len == 2) {
            int l = pos_dist(rng);
            int rpos = pos_dist(rng);
            while (l == rpos) rpos = pos_dist(rng);
            if (l > rpos) std::swap(l, rpos);
            return {MoveType::TwoOpt, l, rpos, 0};
        }
        if (r < 0.75) {
            const int a = pos_dist(rng);
            std::uniform_int_distribution<int> after_dist(lo - 1, hi);
            int after_pos = after_dist(rng);
            while (after_pos == a - 1 || after_pos == a) after_pos = after_dist(rng);
            return {MoveType::Relocate, a, a, after_pos};
        }
        if (r < 0.90 && seg_len >= 4) {
            const int block_len = (seg_len >= 5 && u01(rng) < 0.4) ? 3 : 2;
            std::uniform_int_distribution<int> start_dist(lo, hi - block_len + 1);
            const int a = start_dist(rng);
            const int b = a + block_len - 1;
            std::uniform_int_distribution<int> after_dist(lo - 1, hi);
            int after_pos = after_dist(rng);
            while (after_pos >= a - 1 && after_pos <= b) after_pos = after_dist(rng);
            return {MoveType::OrOpt, a, b, after_pos};
        }
        int i = pos_dist(rng);
        int j = pos_dist(rng);
        while (i == j) j = pos_dist(rng);
        if (i > j) std::swap(i, j);
        return {MoveType::Swap, i, j, 0};
    };

    auto eval_delta = [](const FastRouteState& st, const SampledMove& m) -> double {
        switch (m.type) {
            case MoveType::TwoOpt:
                return st.delta_2opt(m.a, m.b);
            case MoveType::Relocate:
            case MoveType::OrOpt:
                return st.delta_or_opt(m.a, m.b, m.after_pos);
            case MoveType::Swap:
                return st.delta_swap(m.a, m.b);
        }
        return 0.0;
    };
    auto apply_move = [](FastRouteState& st, const SampledMove& m) {
        switch (m.type) {
            case MoveType::TwoOpt:
                st.apply_2opt(m.a, m.b);
                break;
            case MoveType::Relocate:
            case MoveType::OrOpt:
                st.apply_or_opt(m.a, m.b, m.after_pos);
                break;
            case MoveType::Swap:
                st.apply_swap(m.a, m.b);
                break;
        }
    };

    std::uint64_t global_iter = 0;
    std::uint64_t next_log_iter = 1;
    std::uint64_t accepted_moves = 0;

    auto maybe_log = [&](double cur_e, bool force) {
        if (!sa_opts.record_convergence) {
            return;
        }
        if (force || global_iter >= next_log_iter) {
            res.convergence.push_back({global_iter, elapsed_ms_since(t0), cur_e, global_best_energy});
            if (global_iter >= next_log_iter) {
                next_log_iter = std::max(next_log_iter + 1, static_cast<std::uint64_t>(std::ceil(next_log_iter * 1.25)));
            }
        }
    };

    if (sa_opts.record_improvements) maybe_log(global_best_energy, true);
    FastRouteState state;
    for (int r_idx = 0; r_idx < restarts; ++r_idx) {
        std::vector<int> start_route;
        if (r_idx == 0) {
            start_route = seed_heur.route;
        } else if (r_idx % 2 == 1) {
            start_route = global_best_route;
            perturb_route(start_route, ranges, std::max(4, n / 15), rng);
        } else {
            start_route = make_shuffled_route(prio, normal, rng);
        }

        state.init(dm, weights, inst.w_base, start_route);
        std::vector<int> restart_best_route = state.route;
        double restart_best_energy = state.energy;

        // Auto-calibrate initial temperature from sampled positive deltas.
        double t_start = sa_opts.initial_temp;
        if (t_start <= 0.0) {
            double sum_pos = 0.0;
            int cnt_pos = 0;
            for (int s = 0; s < 256; ++s) {
                const SampledMove m = sample_move();
                const double d = eval_delta(state, m);
                if (d > 1e-9) {
                    sum_pos += d;
                    ++cnt_pos;
                }
            }
            const double avg_uphill = (cnt_pos > 0) ? (sum_pos / cnt_pos) : (0.02 * std::max(1.0, state.energy));
            // Accept an average uphill move with ~35% probability at start.
            t_start = avg_uphill / (-std::log(0.35));
            if (r_idx == 1) {
                // Slightly cooler reheat when perturbing the incumbent best route.
                t_start *= 0.45;
            }
        }
        const double t_end = std::max(1e-9, t_start * sa_opts.final_temp_ratio);
        const double alpha = std::pow(t_end / t_start, 1.0 / static_cast<double>(iters_per_restart));
        double temp = t_start;

        const int local_iters = (r_idx == restarts - 1)
            ? (total_iters - iters_per_restart * (restarts - 1))
            : iters_per_restart;

        for (int iter = 0; iter < local_iters; ++iter) {
            ++global_iter;
            const SampledMove m = sample_move();
            const double delta = eval_delta(state, m);

            bool improved = false;
            bool accept = (delta <= 0.0);
            if (!accept && temp > 1e-12) {
                const double prob = std::exp(-delta / temp);
                accept = (u01(rng) < prob);
            }

            if (accept) {
                apply_move(state, m);
                ++accepted_moves;
                if (state.energy < restart_best_energy) {
                    restart_best_energy = state.energy;
                    restart_best_route = state.route;
                }
                if (state.energy < global_best_energy) {
                    global_best_energy = state.energy;
                    global_best_route = state.route;
                    improved = true;
                }
            }

            // Periodically resync prefix sums to eliminate any floating-point drift.
            if ((iter & 4095) == 4095) {
                state.rebuild_from(0);
            }

            maybe_log(state.energy, sa_opts.record_improvements && improved);
            temp *= alpha;
        }

        if (sa_opts.polish_best) {
            state.init(dm, weights, inst.w_base, restart_best_route);
            accepted_moves += polish_local_search(state, ranges, (n <= 220) ? 8 : 4);
            const double exact_e = compute_energy(inst, state.route);
            if (exact_e < global_best_energy) {
                global_best_energy = exact_e;
                global_best_route = state.route;
                if (sa_opts.record_improvements) maybe_log(exact_e, true);
            }
        }
    }

    res.route = std::move(global_best_route);
    res.energy = compute_energy(inst, res.route);
    global_best_energy = res.energy;
    maybe_log(res.energy, true);
    res.states_explored = global_iter;
    res.states_pruned = accepted_moves;
    res.respects_priority = !opts.use_priority || satisfies_priority_constraint(res.route, flags);
    res.elapsed_ms = elapsed_ms_since(t0);
    return res;
}

// ---------------------------------------------------------------------------
// Genetic Algorithm (GA / Memetic GA + 2-opt/Relocate)
// ---------------------------------------------------------------------------

SolveResult solve_genetic_algorithm(
    const ProblemInstance& inst,
    const SolveOptions& opts,
    const GAOptions& requested
) {
    const auto t0 = Clock::now();
    const auto ga_opts = effective_ga_options(requested);
    const int n = static_cast<int>(inst.points.size());

    SolveResult res;
    res.algorithm = ga_opts.memetic_local_search ? "MemeticGA" : "GeneticAlgorithm";
    if (opts.use_priority) {
        res.algorithm += " (priority)";
    }
    if (n == 0) {
        res.elapsed_ms = elapsed_ms_since(t0);
        return res;
    }

    std::vector<bool> flags;
    std::vector<int> prio;
    std::vector<int> normal;
    partition_points(inst, opts, flags, prio, normal);
    const int split_idx = static_cast<int>(prio.size());
    const auto ranges = build_feasible_ranges(n, split_idx);

    if (ranges.empty()) {
        res.route = prio;
        res.route.insert(res.route.end(), normal.begin(), normal.end());
        res.energy = compute_energy(inst, res.route);
        res.respects_priority = !opts.use_priority || satisfies_priority_constraint(res.route, flags);
        res.elapsed_ms = elapsed_ms_since(t0);
        return res;
    }

    const DistanceMatrix dm = DistanceMatrix::build(inst);
    const std::vector<double> weights = extract_weights(inst);
    std::mt19937 rng(ga_opts.seed);
    std::uniform_real_distribution<double> u01(0.0, 1.0);

    const int pop_size = ga_opts.population_size;
    const int generations = ga_opts.generations;
    const int elite_count = std::clamp(ga_opts.elite_count, 1, pop_size / 2);
    const int tour_k = std::clamp(ga_opts.tournament_k, 2, pop_size);

    struct Individual {
        std::vector<int> route;
        double energy = std::numeric_limits<double>::infinity();
    };

    FastRouteState ls_state;
    std::uint64_t total_evals = 0;

    auto educate = [&](Individual& ind) {
        ls_state.init(dm, weights, inst.w_base, ind.route);
        polish_local_search(ls_state, ranges, ga_opts.local_search_budget, &rng);
        ind.route = ls_state.route;
        ind.energy = ls_state.energy;
        ++total_evals;
    };

    // Initialize diverse population: all 4 greedy+2opt solutions + perturbed variants + random permutations.
    std::vector<Individual> pop(static_cast<std::size_t>(pop_size));
    constexpr GreedyStrategy kSeedStrategies[] = {
        GreedyStrategy::NearestNeighbor,
        GreedyStrategy::HeaviestLast,
        GreedyStrategy::WeightedNearest,
        GreedyStrategy::CheapestInsertion,
    };

    std::size_t seeded = 0;
    for (GreedyStrategy s : kSeedStrategies) {
        if (seeded >= pop.size()) break;
        const SolveResult gr = solve_greedy_2opt(inst, s, opts);
        pop[seeded].route = gr.route;
        pop[seeded].energy = gr.energy;
        ++seeded;
        ++total_evals;
    }
    const int perturbed_target = std::min(pop_size / 4, static_cast<int>(seeded) + 10);
    while (static_cast<int>(seeded) < perturbed_target) {
        std::vector<int> r = pop[seeded % 4].route;
        perturb_route(r, ranges, std::max(2, n / 20), rng);
        pop[seeded].route = std::move(r);
        pop[seeded].energy = eval_route_fast(dm, weights, inst.w_base, pop[seeded].route);
        ++seeded;
        ++total_evals;
    }
    while (seeded < pop.size()) {
        pop[seeded].route = make_shuffled_route(prio, normal, rng);
        pop[seeded].energy = eval_route_fast(dm, weights, inst.w_base, pop[seeded].route);
        if (ga_opts.memetic_local_search && u01(rng) < 0.25) {
            educate(pop[seeded]);
        }
        ++seeded;
        ++total_evals;
    }

    auto sort_pop = [](std::vector<Individual>& p) {
        std::sort(p.begin(), p.end(), [](const Individual& a, const Individual& b) {
            return a.energy < b.energy;
        });
    };
    sort_pop(pop);

    double best_energy = pop.front().energy;
    std::vector<int> best_route = pop.front().route;
    int stagnant_gens = 0;

    auto log_gen = [&](int gen) {
        if (ga_opts.record_convergence) {
            res.convergence.push_back({
                static_cast<std::uint64_t>(gen),
                elapsed_ms_since(t0),
                pop.front().energy,
                best_energy,
            });
        }
    };
    log_gen(0);

    std::uniform_int_distribution<int> pop_idx_dist(0, pop_size - 1);
    auto select_parent = [&]() -> const Individual& {
        int best_i = pop_idx_dist(rng);
        for (int t = 1; t < tour_k; ++t) {
            const int cand = pop_idx_dist(rng);
            if (pop[static_cast<std::size_t>(cand)].energy < pop[static_cast<std::size_t>(best_i)].energy) {
                best_i = cand;
            }
        }
        return pop[static_cast<std::size_t>(best_i)];
    };

    std::vector<std::uint8_t> used_stamp(static_cast<std::size_t>(n), 0);
    std::uint8_t stamp = 0;
    std::vector<Individual> next_pop(static_cast<std::size_t>(pop_size));

    for (int gen = 1; gen <= generations; ++gen) {
        const double adaptive_mut = std::min(0.70, ga_opts.mutation_rate + 0.02 * stagnant_gens);

        // Elitism: carry top individuals unchanged.
        for (int e = 0; e < elite_count; ++e) {
            next_pop[static_cast<std::size_t>(e)] = pop[static_cast<std::size_t>(e)];
        }

        // Generate offspring.
        for (int i = elite_count; i < pop_size; ++i) {
            const Individual& p1 = select_parent();
            Individual& child = next_pop[static_cast<std::size_t>(i)];
            child.route.resize(static_cast<std::size_t>(n));

            if (u01(rng) < ga_opts.crossover_rate) {
                const Individual& p2 = select_parent();
                if (++stamp == 0) {
                    std::fill(used_stamp.begin(), used_stamp.end(), 0);
                    stamp = 1;
                }
                if (split_idx > 0 && split_idx < n) {
                    ox_crossover_segment(p1.route, p2.route, 0, split_idx, child.route, used_stamp, stamp, rng);
                    ox_crossover_segment(p1.route, p2.route, split_idx, n, child.route, used_stamp, stamp, rng);
                } else {
                    ox_crossover_segment(p1.route, p2.route, 0, n, child.route, used_stamp, stamp, rng);
                }
            } else {
                child.route = p1.route;
            }

            if (u01(rng) < adaptive_mut) {
                const int mut_steps = (stagnant_gens > 15 && u01(rng) < 0.5) ? 2 : 1;
                for (int m = 0; m < mut_steps; ++m) {
                    random_feasible_mutation(child.route, ranges, rng);
                }
            }

            if (ga_opts.memetic_local_search && u01(rng) < ga_opts.local_search_prob) {
                educate(child);
            } else {
                child.energy = eval_route_fast(dm, weights, inst.w_base, child.route);
                ++total_evals;
            }
        }

        // Periodically inject fresh perturbed solutions on severe stagnation.
        if (stagnant_gens >= 25) {
            const int inject_start = std::max(elite_count, pop_size - pop_size / 5);
            for (int i = inject_start; i < pop_size; ++i) {
                if (i % 2 == 0) {
                    next_pop[static_cast<std::size_t>(i)].route = best_route;
                    perturb_route(next_pop[static_cast<std::size_t>(i)].route, ranges, std::max(4, n / 12), rng);
                } else {
                    next_pop[static_cast<std::size_t>(i)].route = make_shuffled_route(prio, normal, rng);
                }
                if (ga_opts.memetic_local_search) {
                    educate(next_pop[static_cast<std::size_t>(i)]);
                } else {
                    next_pop[static_cast<std::size_t>(i)].energy =
                        eval_route_fast(dm, weights, inst.w_base, next_pop[static_cast<std::size_t>(i)].route);
                    ++total_evals;
                }
            }
            stagnant_gens = 0;
        }

        pop.swap(next_pop);
        sort_pop(pop);

        if (pop.front().energy < best_energy - 1e-9 * (1.0 + best_energy)) {
            best_energy = pop.front().energy;
            best_route = pop.front().route;
            stagnant_gens = 0;
        } else {
            ++stagnant_gens;
        }

        log_gen(gen);
    }

    // Final deterministic polish on the best individual.
    if (ga_opts.memetic_local_search) {
        ls_state.init(dm, weights, inst.w_base, best_route);
        polish_local_search(ls_state, ranges, (n <= 220) ? 8 : 4);
        const double polished_e = compute_energy(inst, ls_state.route);
        if (polished_e < best_energy) {
            best_route = std::move(ls_state.route);
            best_energy = polished_e;
        }
    }

    res.route = std::move(best_route);
    res.energy = compute_energy(inst, res.route);
    if (ga_opts.record_convergence) {
        const double final_ms = elapsed_ms_since(t0);
        const double tol = 1e-12 * (1.0 + std::abs(res.energy));
        if (res.convergence.empty() ||
            std::abs(res.convergence.back().best_energy - res.energy) > tol) {
            res.convergence.push_back({
                static_cast<std::uint64_t>(generations),
                final_ms,
                res.energy,
                res.energy,
            });
        } else {
            res.convergence.back().best_energy = res.energy;
        }
    }
    res.states_explored = total_evals;
    res.respects_priority = !opts.use_priority || satisfies_priority_constraint(res.route, flags);
    res.elapsed_ms = elapsed_ms_since(t0);
    return res;
}

} // namespace robot
