#include "core/bitmask_dp.hpp"

#include <algorithm>
#include <bit>
#include <chrono>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

namespace robot {
namespace {

using Clock = std::chrono::steady_clock;

double elapsed_ms_since(Clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

struct PhaseResult {
    // Minimum cost to reach each ending local index inside the full subset mask.
    std::vector<double> end_costs;
    // Full subset DP table reconstruction data.
    std::vector<std::uint8_t> parent;
    std::uint64_t transitions = 0;
};

// Solves bitmask DP over `nodes` with starting carried weight `start_carried`.
// init_cost[k] is the cost to arrive at nodes[k] from the previous stage (origin or bridge).
// Does NOT add the trailing edge back to origin / next stage.
PhaseResult run_subset_dp(
    const DistanceMatrix& dm,
    const std::vector<double>& all_weights,
    const std::vector<int>& nodes,
    double start_carried,
    const std::vector<double>& init_cost
) {
    const int k = static_cast<int>(nodes.size());
    const std::uint32_t num_masks = 1u << k;
    const std::uint32_t full = num_masks - 1u;
    const std::size_t state_count = static_cast<std::size_t>(num_masks) * static_cast<std::size_t>(k);

    constexpr double INF = std::numeric_limits<double>::infinity();
    std::vector<double> dp(state_count, INF);
    std::vector<std::uint8_t> parent(state_count, 0);

    std::vector<double> local_w(static_cast<std::size_t>(k), 0.0);
    std::vector<double> local_dist(static_cast<std::size_t>(k) * static_cast<std::size_t>(k), 0.0);
    for (int a = 0; a < k; ++a) {
        const int ga = nodes[static_cast<std::size_t>(a)];
        local_w[static_cast<std::size_t>(a)] = all_weights[static_cast<std::size_t>(ga)];
        for (int b = 0; b < k; ++b) {
            const int gb = nodes[static_cast<std::size_t>(b)];
            local_dist[static_cast<std::size_t>(a) * k + b] = dm.at(ga, gb);
        }
    }

    // Precompute carried weight after picking each subset in O(2^k).
    std::vector<double> carried_w(num_masks, start_carried);
    for (std::uint32_t mask = 1; mask < num_masks; ++mask) {
        const std::uint32_t lsb = mask & (~mask + 1u);
        const int bit = std::countr_zero(lsb);
        carried_w[mask] = carried_w[mask ^ lsb] + local_w[static_cast<std::size_t>(bit)];
    }

    for (int a = 0; a < k; ++a) {
        dp[(static_cast<std::size_t>(1u) << a) * k + a] = init_cost[static_cast<std::size_t>(a)];
    }

    std::uint64_t transitions = 0;
    for (std::uint32_t mask = 1; mask < full; ++mask) {
        const std::size_t base = static_cast<std::size_t>(mask) * k;
        const double cw = carried_w[mask];
        const std::uint32_t unset_all = full ^ mask;

        std::uint32_t active = mask;
        while (active != 0) {
            const int i = std::countr_zero(active);
            active &= (active - 1u);

            const double cur_cost = dp[base + i];
            if (cur_cost == INF) {
                continue;
            }
            const double* dist_row = local_dist.data() + static_cast<std::size_t>(i) * k;

            std::uint32_t rem = unset_all;
            while (rem != 0) {
                const int j = std::countr_zero(rem);
                rem &= (rem - 1u);

                const std::uint32_t next_mask = mask | (1u << j);
                const std::size_t next_idx = static_cast<std::size_t>(next_mask) * k + j;
                const double cand = cur_cost + dist_row[j] * cw;
                if (cand < dp[next_idx]) {
                    dp[next_idx] = cand;
                    parent[next_idx] = static_cast<std::uint8_t>(i);
                }
                ++transitions;
            }
        }
    }

    std::vector<double> end_costs(static_cast<std::size_t>(k), INF);
    const std::size_t full_base = static_cast<std::size_t>(full) * k;
    for (int a = 0; a < k; ++a) {
        end_costs[static_cast<std::size_t>(a)] = dp[full_base + a];
    }

    return {std::move(end_costs), std::move(parent), transitions};
}

std::vector<int> reconstruct_subset_path(
    const std::vector<int>& nodes,
    const std::vector<std::uint8_t>& parent,
    int last_local
) {
    const int k = static_cast<int>(nodes.size());
    std::vector<int> path(static_cast<std::size_t>(k));
    std::uint32_t mask = (1u << k) - 1u;
    int cur = last_local;
    for (int pos = k - 1; pos >= 0; --pos) {
        path[static_cast<std::size_t>(pos)] = nodes[static_cast<std::size_t>(cur)];
        const int prev = static_cast<int>(parent[static_cast<std::size_t>(mask) * k + cur]);
        mask ^= (1u << cur);
        cur = prev;
    }
    return path;
}

} // namespace

std::uint64_t estimate_bitmask_dp_bytes(int n, int p) {
    if (n <= 0) {
        return 0;
    }
    const auto phase_bytes = [](int k) -> std::uint64_t {
        if (k <= 0) {
            return 0;
        }
        if (k >= 30) {
            return std::numeric_limits<std::uint64_t>::max() / 2;
        }
        const std::uint64_t masks = 1ull << k;
        const std::uint64_t states = masks * static_cast<std::uint64_t>(k);
        // dp (double) + parent (uint8_t) + carried_w (double)
        return states * (sizeof(double) + sizeof(std::uint8_t)) + masks * sizeof(double);
    };
    if (p <= 0 || p >= n) {
        return phase_bytes(n);
    }
    return phase_bytes(p) + phase_bytes(n - p);
}

SolveResult solve_bitmask_dp(
    const ProblemInstance& inst,
    const SolveOptions& opts,
    std::uint64_t max_memory_bytes
) {
    const auto t0 = Clock::now();
    const int n = static_cast<int>(inst.points.size());

    SolveResult res;
    res.algorithm = opts.use_priority ? "BitmaskDP (priority)" : "BitmaskDP";
    res.is_exact = true;
    if (n == 0) {
        res.elapsed_ms = elapsed_ms_since(t0);
        return res;
    }

    std::vector<bool> flags;
    std::vector<int> prio;
    std::vector<int> normal;
    partition_points(inst, opts, flags, prio, normal);

    const int p = static_cast<int>(prio.size());
    const int q = static_cast<int>(normal.size());
    if (n > 30 || p > 22 || q > 22 || (p == 0 && n > 22) || (q == 0 && n > 22)) {
        throw std::invalid_argument(
            "BitmaskDP phase size exceeds supported limit (N=" + std::to_string(n) +
            ", P=" + std::to_string(p) + ", Q=" + std::to_string(q) + ")."
        );
    }

    const std::uint64_t est_bytes = estimate_bitmask_dp_bytes(n, p);
    if (est_bytes > max_memory_bytes) {
        throw std::invalid_argument(
            "BitmaskDP estimated memory (" + std::to_string(est_bytes / (1024 * 1024)) +
            " MiB) exceeds limit (" + std::to_string(max_memory_bytes / (1024 * 1024)) + " MiB)."
        );
    }

    const DistanceMatrix dm = DistanceMatrix::build(inst);
    std::vector<double> weights(static_cast<std::size_t>(n), 0.0);
    double total_weight = 0.0;
    for (int i = 0; i < n; ++i) {
        weights[static_cast<std::size_t>(i)] = inst.points[static_cast<std::size_t>(i)].weight;
        total_weight += weights[static_cast<std::size_t>(i)];
    }

    constexpr double INF = std::numeric_limits<double>::infinity();

    if (p == 0 || q == 0) {
        // Single-phase DP (unconstrained or all points share the same priority class).
        const std::vector<int>& nodes = (p == 0) ? normal : prio;
        std::vector<double> init_cost(static_cast<std::size_t>(n));
        for (int a = 0; a < n; ++a) {
            init_cost[static_cast<std::size_t>(a)] =
                dm.from_origin(nodes[static_cast<std::size_t>(a)]) * inst.w_base;
        }
        PhaseResult pr = run_subset_dp(dm, weights, nodes, inst.w_base, init_cost);

        double best = INF;
        int best_last = 0;
        const double final_carried = inst.w_base + total_weight;
        for (int a = 0; a < n; ++a) {
            const double cand = pr.end_costs[static_cast<std::size_t>(a)] +
                                dm.to_origin(nodes[static_cast<std::size_t>(a)]) * final_carried;
            if (cand < best) {
                best = cand;
                best_last = a;
            }
        }
        res.route = reconstruct_subset_path(nodes, pr.parent, best_last);
        res.states_explored = pr.transitions;
    } else {
        // Two-phase exact priority-constrained DP:
        // Phase 1 over priority subset P (starting from origin with W_base).
        std::vector<double> init_p(static_cast<std::size_t>(p));
        double prio_weight = 0.0;
        for (int a = 0; a < p; ++a) {
            const int ga = prio[static_cast<std::size_t>(a)];
            init_p[static_cast<std::size_t>(a)] = dm.from_origin(ga) * inst.w_base;
            prio_weight += weights[static_cast<std::size_t>(ga)];
        }
        PhaseResult pr1 = run_subset_dp(dm, weights, prio, inst.w_base, init_p);

        // Exact bridge from last priority node a -> first normal node b.
        const double carried_after_prio = inst.w_base + prio_weight;
        std::vector<double> init_q(static_cast<std::size_t>(q), INF);
        std::vector<int> bridge_prev_p(static_cast<std::size_t>(q), 0);
        for (int b = 0; b < q; ++b) {
            const int gb = normal[static_cast<std::size_t>(b)];
            for (int a = 0; a < p; ++a) {
                const int ga = prio[static_cast<std::size_t>(a)];
                const double cand =
                    pr1.end_costs[static_cast<std::size_t>(a)] + dm.at(ga, gb) * carried_after_prio;
                if (cand < init_q[static_cast<std::size_t>(b)]) {
                    init_q[static_cast<std::size_t>(b)] = cand;
                    bridge_prev_p[static_cast<std::size_t>(b)] = a;
                }
            }
        }

        // Phase 2 over normal subset Q (starting with W_base + W_prio_total).
        PhaseResult pr2 = run_subset_dp(dm, weights, normal, carried_after_prio, init_q);

        double best = INF;
        int best_last_q = 0;
        const double final_carried = inst.w_base + total_weight;
        for (int b = 0; b < q; ++b) {
            const double cand = pr2.end_costs[static_cast<std::size_t>(b)] +
                                dm.to_origin(normal[static_cast<std::size_t>(b)]) * final_carried;
            if (cand < best) {
                best = cand;
                best_last_q = b;
            }
        }

        const std::vector<int> path_q = reconstruct_subset_path(normal, pr2.parent, best_last_q);
        // Find which local index in `normal` started `path_q`.
        int first_q_local = 0;
        for (int b = 0; b < q; ++b) {
            if (normal[static_cast<std::size_t>(b)] == path_q.front()) {
                first_q_local = b;
                break;
            }
        }
        const int last_p_local = bridge_prev_p[static_cast<std::size_t>(first_q_local)];
        const std::vector<int> path_p = reconstruct_subset_path(prio, pr1.parent, last_p_local);

        res.route.reserve(static_cast<std::size_t>(n));
        res.route.insert(res.route.end(), path_p.begin(), path_p.end());
        res.route.insert(res.route.end(), path_q.begin(), path_q.end());
        res.states_explored = pr1.transitions + pr2.transitions +
                              static_cast<std::uint64_t>(p) * static_cast<std::uint64_t>(q);
    }

    res.energy = compute_energy(inst, res.route);
    res.respects_priority = !opts.use_priority || satisfies_priority_constraint(res.route, flags);
    res.elapsed_ms = elapsed_ms_since(t0);
    return res;
}

} // namespace robot
