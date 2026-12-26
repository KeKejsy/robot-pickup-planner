#pragma once

#include "core/problem.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace robot {

// Flat symmetric distance matrix: indices [0, n) are points, index n is origin (0, 0).
class DistanceMatrix {
public:
    DistanceMatrix() = default;
    static DistanceMatrix build(const ProblemInstance& inst);

    int n() const noexcept { return n_; }
    int origin() const noexcept { return n_; }

    double at(int a, int b) const noexcept {
        return data_[static_cast<std::size_t>(a) * static_cast<std::size_t>(stride_) +
                     static_cast<std::size_t>(b)];
    }

    double from_origin(int p) const noexcept { return at(n_, p); }
    double to_origin(int p) const noexcept { return at(p, n_); }

private:
    int n_ = 0;
    int stride_ = 0;
    std::vector<double> data_;
};

struct SolveOptions {
    bool use_priority = false;
    PriorityMode priority_mode = PriorityMode::Manual;
    double weight_threshold = 0.0;
};

struct ConvergencePoint {
    std::uint64_t iteration = 0;
    double elapsed_ms = 0.0;
    double current_energy = 0.0;
    double best_energy = 0.0;
};

struct SolveResult {
    std::string algorithm;
    std::vector<int> route;
    double energy = 0.0;
    double elapsed_ms = 0.0;
    std::uint64_t states_explored = 0;
    std::uint64_t states_pruned = 0;
    bool is_exact = false;
    bool respects_priority = true;
    std::vector<ConvergencePoint> convergence;
};

// A heuristic incumbent is a comparison point, not a proof of optimality.
struct EnergyReference {
    std::optional<double> energy;
    bool exact = false;

    void consider(const SolveResult& result) noexcept;
    std::optional<double> gap_percent(double value) const noexcept;
};

// Splits point indices [0, N) into (priority_indices, normal_indices) when use_priority is true.
// When use_priority is false, priority_indices is empty and normal_indices contains [0, N).
void partition_points(
    const ProblemInstance& inst,
    const SolveOptions& opts,
    std::vector<bool>& out_flags,
    std::vector<int>& out_priority,
    std::vector<int>& out_normal
);

} // namespace robot
