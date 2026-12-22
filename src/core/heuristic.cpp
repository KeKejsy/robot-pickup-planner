#include "core/heuristic.hpp"

#include <algorithm>
#include <chrono>
#include <limits>
#include <numeric>
#include <vector>

namespace robot {
namespace {

using Clock = std::chrono::steady_clock;

double elapsed_ms_since(Clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

std::vector<double> extract_weights(const ProblemInstance& inst) {
    std::vector<double> weights(inst.points.size(), 0.0);
    for (std::size_t i = 0; i < inst.points.size(); ++i) {
        weights[i] = inst.points[i].weight;
    }
    return weights;
}

std::vector<int> build_nearest_neighbor(
    const DistanceMatrix& dm,
    const std::vector<int>& prio,
    const std::vector<int>& normal
) {
    std::vector<int> route;
    route.reserve(prio.size() + normal.size());
    int cur = dm.origin();

    auto append_segment = [&](const std::vector<int>& seg) {
        std::vector<bool> used(seg.size(), false);
        for (std::size_t step = 0; step < seg.size(); ++step) {
            double best_d = std::numeric_limits<double>::infinity();
            std::size_t best_pos = 0;
            for (std::size_t i = 0; i < seg.size(); ++i) {
                if (used[i]) {
                    continue;
                }
                const double d = dm.at(cur, seg[i]);
                if (d < best_d) {
                    best_d = d;
                    best_pos = i;
                }
            }
            used[best_pos] = true;
            cur = seg[best_pos];
            route.push_back(cur);
        }
    };

    append_segment(prio);
    append_segment(normal);
    return route;
}

std::vector<int> build_heaviest_last(
    const DistanceMatrix& dm,
    const std::vector<double>& weights,
    const std::vector<int>& prio,
    const std::vector<int>& normal
) {
    auto sort_seg = [&](std::vector<int> seg) {
        std::sort(seg.begin(), seg.end(), [&](int a, int b) {
            const double wa = weights[static_cast<std::size_t>(a)];
            const double wb = weights[static_cast<std::size_t>(b)];
            if (wa != wb) {
                return wa < wb;
            }
            return dm.from_origin(a) < dm.from_origin(b);
        });
        return seg;
    };

    std::vector<int> sp = sort_seg(prio);
    std::vector<int> sn = sort_seg(normal);
    sp.insert(sp.end(), sn.begin(), sn.end());
    return sp;
}

std::vector<int> build_weighted_nearest(
    const DistanceMatrix& dm,
    const std::vector<double>& weights,
    const std::vector<int>& prio,
    const std::vector<int>& normal
) {
    double sum_w = 0.0;
    for (double w : weights) {
        sum_w += w;
    }
    const double avg_w = weights.empty() ? 1.0 : std::max(1e-9, sum_w / weights.size());
    constexpr double ALPHA = 1.5;

    std::vector<int> route;
    route.reserve(prio.size() + normal.size());
    int cur = dm.origin();

    auto append_segment = [&](const std::vector<int>& seg) {
        std::vector<bool> used(seg.size(), false);
        for (std::size_t step = 0; step < seg.size(); ++step) {
            double best_score = std::numeric_limits<double>::infinity();
            std::size_t best_pos = 0;
            for (std::size_t i = 0; i < seg.size(); ++i) {
                if (used[i]) {
                    continue;
                }
                const int u = seg[i];
                const double norm_w = (sum_w > 0.0) ? (weights[static_cast<std::size_t>(u)] / avg_w) : 0.0;
                const double score = dm.at(cur, u) * (1.0 + ALPHA * norm_w);
                if (score < best_score) {
                    best_score = score;
                    best_pos = i;
                }
            }
            used[best_pos] = true;
            cur = seg[best_pos];
            route.push_back(cur);
        }
    };

    append_segment(prio);
    append_segment(normal);
    return route;
}

// Exact cheapest-insertion using O(1) incremental energy delta via suffix distances.
std::vector<int> build_cheapest_insertion(
    const DistanceMatrix& dm,
    const std::vector<double>& weights,
    double w_base,
    const std::vector<int>& prio,
    const std::vector<int>& normal
) {
    std::vector<int> route;
    route.reserve(prio.size() + normal.size());
    const int origin = dm.origin();

    auto insert_segment = [&](const std::vector<int>& seg, std::size_t start_pos) {
        std::vector<bool> used(seg.size(), false);
        for (std::size_t step = 0; step < seg.size(); ++step) {
            const std::size_t len = route.size();
            // Build node sequence v[0..len+1] with v[0]=v[len+1]=origin,
            // carried weight before edge k, and suffix distances from edge k onward.
            std::vector<int> v(len + 2);
            v[0] = origin;
            for (std::size_t k = 0; k < len; ++k) {
                v[k + 1] = route[k];
            }
            v[len + 1] = origin;

            std::vector<double> carried(len + 1, w_base);
            for (std::size_t k = 1; k <= len; ++k) {
                carried[k] = carried[k - 1] + weights[static_cast<std::size_t>(v[k])];
            }
            std::vector<double> suff_dist(len + 2, 0.0);
            for (std::size_t k = len + 1; k-- > 0;) {
                suff_dist[k] = suff_dist[k + 1] + dm.at(v[k], v[k + 1]);
            }

            double best_delta = std::numeric_limits<double>::infinity();
            std::size_t best_item = 0;
            std::size_t best_insert_pos = start_pos;

            for (std::size_t i = 0; i < seg.size(); ++i) {
                if (used[i]) {
                    continue;
                }
                const int u = seg[i];
                const double wu = weights[static_cast<std::size_t>(u)];

                for (std::size_t pos = start_pos; pos <= len; ++pos) {
                    const int a = v[pos];
                    const int b = v[pos + 1];
                    const double wp = carried[pos];
                    // Replace edge (a,b) at load wp with (a,u) at wp and (u,b) at wp+wu,
                    // plus wu applied to every subsequent edge (pos+1 .. len).
                    const double delta =
                        dm.at(a, u) * wp +
                        dm.at(u, b) * (wp + wu) -
                        dm.at(a, b) * wp +
                        wu * suff_dist[pos + 1];
                    if (delta < best_delta) {
                        best_delta = delta;
                        best_item = i;
                        best_insert_pos = pos;
                    }
                }
            }

            used[best_item] = true;
            route.insert(route.begin() + static_cast<std::ptrdiff_t>(best_insert_pos), seg[best_item]);
        }
    };

    insert_segment(prio, 0);
    insert_segment(normal, prio.size());
    return route;
}

std::vector<int> construct_initial_route(
    const DistanceMatrix& dm,
    const std::vector<double>& weights,
    double w_base,
    GreedyStrategy strategy,
    const std::vector<int>& prio,
    const std::vector<int>& normal
) {
    switch (strategy) {
        case GreedyStrategy::NearestNeighbor:
            return build_nearest_neighbor(dm, prio, normal);
        case GreedyStrategy::HeaviestLast:
            return build_heaviest_last(dm, weights, prio, normal);
        case GreedyStrategy::WeightedNearest:
            return build_weighted_nearest(dm, weights, prio, normal);
        case GreedyStrategy::CheapestInsertion:
            return build_cheapest_insertion(dm, weights, w_base, prio, normal);
    }
    return build_nearest_neighbor(dm, prio, normal);
}

void rebuild_prefixes(
    const DistanceMatrix& dm,
    const std::vector<double>& weights,
    double w_base,
    const std::vector<int>& route,
    std::vector<int>& v,
    std::vector<double>& carried,
    std::vector<double>& pref_dist,
    std::vector<double>& pref_ed
) {
    const std::size_t n = route.size();
    v[0] = dm.origin();
    for (std::size_t i = 0; i < n; ++i) {
        v[i + 1] = route[i];
    }
    v[n + 1] = dm.origin();

    carried[0] = w_base;
    pref_dist[0] = 0.0;
    pref_ed[0] = 0.0;
    for (std::size_t k = 0; k <= n; ++k) {
        const double d = dm.at(v[k], v[k + 1]);
        pref_dist[k + 1] = pref_dist[k] + d;
        pref_ed[k + 1] = pref_ed[k] + carried[k] * d;
        if (k < n) {
            carried[k + 1] = carried[k] + weights[static_cast<std::size_t>(v[k + 1])];
        }
    }
}

} // namespace

const char* greedy_strategy_name(GreedyStrategy strategy) noexcept {
    switch (strategy) {
        case GreedyStrategy::NearestNeighbor:
            return "NearestNeighbor";
        case GreedyStrategy::HeaviestLast:
            return "HeaviestLast";
        case GreedyStrategy::WeightedNearest:
            return "WeightedNearest";
        case GreedyStrategy::CheapestInsertion:
            return "CheapestInsertion";
    }
    return "Unknown";
}

SolveResult solve_greedy(
    const ProblemInstance& inst,
    GreedyStrategy strategy,
    const SolveOptions& opts
) {
    const auto t0 = Clock::now();
    SolveResult res;
    res.algorithm = greedy_strategy_name(strategy);
    if (opts.use_priority) {
        res.algorithm += " (priority)";
    }
    if (inst.points.empty()) {
        res.elapsed_ms = elapsed_ms_since(t0);
        return res;
    }

    std::vector<bool> flags;
    std::vector<int> prio;
    std::vector<int> normal;
    partition_points(inst, opts, flags, prio, normal);

    const DistanceMatrix dm = DistanceMatrix::build(inst);
    const std::vector<double> weights = extract_weights(inst);
    res.route = construct_initial_route(dm, weights, inst.w_base, strategy, prio, normal);
    res.energy = compute_energy(inst, res.route);
    res.respects_priority = !opts.use_priority || satisfies_priority_constraint(res.route, flags);
    res.elapsed_ms = elapsed_ms_since(t0);
    return res;
}

std::uint64_t improve_2opt_inplace(
    const DistanceMatrix& dm,
    const std::vector<double>& weights,
    double w_base,
    std::vector<int>& route,
    int split_idx
) {
    const int n = static_cast<int>(route.size());
    if (n < 2) {
        return 0;
    }

    // Build feasible reversal ranges (1-based indices inside padded array v[0..n+1]).
    std::vector<std::pair<int, int>> ranges;
    if (split_idx > 0 && split_idx < n) {
        ranges.emplace_back(1, split_idx);
        ranges.emplace_back(split_idx + 1, n);
    } else {
        ranges.emplace_back(1, n);
    }

    std::vector<int> v(static_cast<std::size_t>(n + 2));
    std::vector<double> carried(static_cast<std::size_t>(n + 1));
    std::vector<double> pref_dist(static_cast<std::size_t>(n + 2));
    std::vector<double> pref_ed(static_cast<std::size_t>(n + 2));

    rebuild_prefixes(dm, weights, w_base, route, v, carried, pref_dist, pref_ed);

    std::uint64_t moves = 0;
    bool improved = true;
    while (improved) {
        improved = false;
        double best_gain = 0.0;
        int best_l = -1;
        int best_r = -1;

        for (const auto& [lo, hi] : ranges) {
            for (int l = lo; l < hi; ++l) {
                const double w_before = carried[static_cast<std::size_t>(l - 1)];
                const double d_left_old = dm.at(v[static_cast<std::size_t>(l - 1)], v[static_cast<std::size_t>(l)]);
                const double pd_l = pref_dist[static_cast<std::size_t>(l)];
                const double pe_l = pref_ed[static_cast<std::size_t>(l)];

                for (int r = l + 1; r <= hi; ++r) {
                    const double w_after = carried[static_cast<std::size_t>(r)];
                    const double internal_dist = pref_dist[static_cast<std::size_t>(r)] - pd_l;
                    const double internal_ed_old = pref_ed[static_cast<std::size_t>(r)] - pe_l;

                    // Reversing [l, r] replaces each internal edge weight W_k with
                    // (W_{l-1} + W_r) - W_k (exact due to Euclidean distance symmetry).
                    const double internal_ed_new =
                        (w_before + w_after) * internal_dist - internal_ed_old;

                    const double old_cost =
                        d_left_old * w_before +
                        internal_ed_old +
                        dm.at(v[static_cast<std::size_t>(r)], v[static_cast<std::size_t>(r + 1)]) * w_after;

                    const double new_cost =
                        dm.at(v[static_cast<std::size_t>(l - 1)], v[static_cast<std::size_t>(r)]) * w_before +
                        internal_ed_new +
                        dm.at(v[static_cast<std::size_t>(l)], v[static_cast<std::size_t>(r + 1)]) * w_after;

                    const double gain = old_cost - new_cost;
                    const double tol = 1e-9 * (1.0 + old_cost);
                    if (gain > tol && gain > best_gain) {
                        best_gain = gain;
                        best_l = l;
                        best_r = r;
                    }
                }
            }
        }

        if (best_l != -1) {
            std::reverse(route.begin() + (best_l - 1), route.begin() + best_r);
            rebuild_prefixes(dm, weights, w_base, route, v, carried, pref_dist, pref_ed);
            ++moves;
            improved = true;
        }
    }

    return moves;
}

SolveResult solve_greedy_2opt(
    const ProblemInstance& inst,
    GreedyStrategy strategy,
    const SolveOptions& opts
) {
    const auto t0 = Clock::now();
    SolveResult res;
    res.algorithm = std::string(greedy_strategy_name(strategy)) + " + 2-opt";
    if (opts.use_priority) {
        res.algorithm += " (priority)";
    }
    if (inst.points.empty()) {
        res.elapsed_ms = elapsed_ms_since(t0);
        return res;
    }

    std::vector<bool> flags;
    std::vector<int> prio;
    std::vector<int> normal;
    partition_points(inst, opts, flags, prio, normal);

    const DistanceMatrix dm = DistanceMatrix::build(inst);
    const std::vector<double> weights = extract_weights(inst);
    res.route = construct_initial_route(dm, weights, inst.w_base, strategy, prio, normal);
    res.states_explored = improve_2opt_inplace(
        dm, weights, inst.w_base, res.route, static_cast<int>(prio.size())
    );
    res.energy = compute_energy(inst, res.route);
    res.respects_priority = !opts.use_priority || satisfies_priority_constraint(res.route, flags);
    res.elapsed_ms = elapsed_ms_since(t0);
    return res;
}

SolveResult solve_multi_greedy_2opt(
    const ProblemInstance& inst,
    const SolveOptions& opts
) {
    const auto t0 = Clock::now();
    constexpr GreedyStrategy kStrategies[] = {
        GreedyStrategy::NearestNeighbor,
        GreedyStrategy::HeaviestLast,
        GreedyStrategy::WeightedNearest,
        GreedyStrategy::CheapestInsertion,
    };

    SolveResult best;
    bool has_best = false;
    std::uint64_t total_moves = 0;

    for (GreedyStrategy s : kStrategies) {
        SolveResult cand = solve_greedy_2opt(inst, s, opts);
        total_moves += cand.states_explored;
        if (!has_best || cand.energy < best.energy) {
            best = std::move(cand);
            has_best = true;
        }
    }

    best.algorithm = opts.use_priority ? "MultiGreedy + 2-opt (priority)" : "MultiGreedy + 2-opt";
    best.states_explored = total_moves;
    best.elapsed_ms = elapsed_ms_since(t0);
    return best;
}

} // namespace robot
