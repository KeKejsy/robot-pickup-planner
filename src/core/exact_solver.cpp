#include "core/exact_solver.hpp"
#include "core/heuristic.hpp"

#include <algorithm>
#include <chrono>
#include <limits>
#include <stdexcept>
#include <vector>

namespace robot {
namespace {

using Clock = std::chrono::steady_clock;

double elapsed_ms_since(Clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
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

struct BacktrackContext {
    const DistanceMatrix& dm;
    const std::vector<double>& weights;
    const std::vector<bool>& is_priority;
    int n = 0;
    int origin = 0;
    std::vector<bool> visited;
    std::vector<int> current_route;
    std::vector<int> best_route;
    double best_energy = std::numeric_limits<double>::infinity();
    std::uint64_t states_explored = 0;
    std::uint64_t states_pruned = 0;
    bool pruning = true;

    // Admissible lower bound: sum of minimum outgoing edge costs over disjoint
    // remaining source vertices ({cur} U unvisited), each weighted by its minimum
    // possible carried load.
    double compute_lower_bound(int cur, double cur_carried) const noexcept {
        double lb = 0.0;
        double min_from_cur = std::numeric_limits<double>::infinity();

        for (int u = 0; u < n; ++u) {
            if (visited[static_cast<std::size_t>(u)]) {
                continue;
            }
            const double d_cur_u = dm.at(cur, u);
            if (d_cur_u < min_from_cur) {
                min_from_cur = d_cur_u;
            }

            double min_out_u = dm.at(u, origin);
            for (int v = 0; v < n; ++v) {
                if (v == u || visited[static_cast<std::size_t>(v)]) {
                    continue;
                }
                const double d_uv = dm.at(u, v);
                if (d_uv < min_out_u) {
                    min_out_u = d_uv;
                }
            }
            lb += min_out_u * (cur_carried + weights[static_cast<std::size_t>(u)]);
        }

        if (min_from_cur < std::numeric_limits<double>::infinity()) {
            lb += min_from_cur * cur_carried;
        }
        return lb;
    }

    void dfs(int depth, int cur, double cur_energy, double cur_carried, int prio_remaining) {
        ++states_explored;

        if (depth == n) {
            const double total = cur_energy + dm.at(cur, origin) * cur_carried;
            if (total < best_energy) {
                best_energy = total;
                best_route = current_route;
            }
            return;
        }

        const double tol = 1e-10 * (1.0 + std::max(0.0, best_energy));
        if (pruning && cur_energy + compute_lower_bound(cur, cur_carried) > best_energy + tol) {
            ++states_pruned;
            return;
        }

        struct Candidate {
            int node;
            double dist;
        };
        std::vector<Candidate> candidates;
        candidates.reserve(static_cast<std::size_t>(n - depth));
        for (int u = 0; u < n; ++u) {
            if (visited[static_cast<std::size_t>(u)]) {
                continue;
            }
            if (prio_remaining > 0 && !is_priority[static_cast<std::size_t>(u)]) {
                continue;
            }
            candidates.push_back({u, dm.at(cur, u)});
        }
        std::sort(candidates.begin(), candidates.end(), [](const Candidate& a, const Candidate& b) {
            return a.dist < b.dist;
        });

        for (const Candidate& cand : candidates) {
            const int u = cand.node;
            const double next_energy = cur_energy + cand.dist * cur_carried;
            if (pruning && next_energy > best_energy + tol) {
                ++states_pruned;
                continue;
            }

            visited[static_cast<std::size_t>(u)] = true;
            current_route[static_cast<std::size_t>(depth)] = u;
            const int next_prio_rem =
                prio_remaining - (is_priority[static_cast<std::size_t>(u)] ? 1 : 0);
            dfs(
                depth + 1,
                u,
                next_energy,
                cur_carried + weights[static_cast<std::size_t>(u)],
                next_prio_rem
            );
            visited[static_cast<std::size_t>(u)] = false;
        }
    }
};

} // namespace

SolveResult solve_brute_force(const ProblemInstance& inst, const SolveOptions& opts) {
    const auto t0 = Clock::now();
    const int n = static_cast<int>(inst.points.size());
    if (n > 12) {
        throw std::invalid_argument(
            "Brute-force solver supports N <= 12 (received N=" + std::to_string(n) + ")."
        );
    }

    SolveResult res;
    res.algorithm = opts.use_priority ? "BruteForce (priority)" : "BruteForce";
    res.is_exact = true;
    if (n == 0) {
        res.elapsed_ms = elapsed_ms_since(t0);
        return res;
    }

    std::vector<bool> flags;
    std::vector<int> prio;
    std::vector<int> normal;
    partition_points(inst, opts, flags, prio, normal);
    std::sort(prio.begin(), prio.end());
    std::sort(normal.begin(), normal.end());

    const DistanceMatrix dm = DistanceMatrix::build(inst);
    std::vector<double> weights(static_cast<std::size_t>(n), 0.0);
    for (int i = 0; i < n; ++i) {
        weights[static_cast<std::size_t>(i)] = inst.points[static_cast<std::size_t>(i)].weight;
    }

    std::vector<int> perm(static_cast<std::size_t>(n));
    double best_energy = std::numeric_limits<double>::infinity();
    std::vector<int> best_route;
    std::uint64_t explored = 0;

    do {
        std::copy(prio.begin(), prio.end(), perm.begin());
        const auto normal_begin = perm.begin() + static_cast<std::ptrdiff_t>(prio.size());
        do {
            std::copy(normal.begin(), normal.end(), normal_begin);
            ++explored;
            const double e = eval_route_fast(dm, weights, inst.w_base, perm);
            if (e < best_energy) {
                best_energy = e;
                best_route = perm;
            }
        } while (std::next_permutation(normal.begin(), normal.end()));
    } while (std::next_permutation(prio.begin(), prio.end()));

    res.route = std::move(best_route);
    res.energy = compute_energy(inst, res.route);
    res.states_explored = explored;
    res.respects_priority = !opts.use_priority || satisfies_priority_constraint(res.route, flags);
    res.elapsed_ms = elapsed_ms_since(t0);
    return res;
}

SolveResult solve_backtracking(
    const ProblemInstance& inst,
    const SolveOptions& opts,
    bool warm_start,
    bool pruning
) {
    const auto t0 = Clock::now();
    const int n = static_cast<int>(inst.points.size());
    if (n > 16) {
        throw std::invalid_argument(
            "Backtracking solver supports N <= 16 (received N=" + std::to_string(n) + ")."
        );
    }

    SolveResult res;
    res.algorithm = warm_start ? "Backtracking (warm)" : "Backtracking";
    if (!pruning) res.algorithm += " (unpruned)";
    if (opts.use_priority) {
        res.algorithm += " (priority)";
    }
    res.is_exact = true;
    if (n == 0) {
        res.elapsed_ms = elapsed_ms_since(t0);
        return res;
    }

    std::vector<bool> flags;
    std::vector<int> prio;
    std::vector<int> normal;
    partition_points(inst, opts, flags, prio, normal);

    const DistanceMatrix dm = DistanceMatrix::build(inst);
    std::vector<double> weights(static_cast<std::size_t>(n), 0.0);
    for (int i = 0; i < n; ++i) {
        weights[static_cast<std::size_t>(i)] = inst.points[static_cast<std::size_t>(i)].weight;
    }

    BacktrackContext ctx{
        dm,
        weights,
        flags,
        n,
        dm.origin(),
        std::vector<bool>(static_cast<std::size_t>(n), false),
        std::vector<int>(static_cast<std::size_t>(n), 0),
        {},
        std::numeric_limits<double>::infinity(),
        0,
        0,
        pruning,
    };

    if (warm_start) {
        const SolveResult init = solve_multi_greedy_2opt(inst, opts);
        ctx.best_energy = init.energy;
        ctx.best_route = init.route;
    }

    ctx.dfs(0, dm.origin(), 0.0, inst.w_base, static_cast<int>(prio.size()));

    res.route = std::move(ctx.best_route);
    res.energy = compute_energy(inst, res.route);
    res.states_explored = ctx.states_explored;
    res.states_pruned = ctx.states_pruned;
    res.respects_priority = !opts.use_priority || satisfies_priority_constraint(res.route, flags);
    res.elapsed_ms = elapsed_ms_since(t0);
    return res;
}

} // namespace robot
