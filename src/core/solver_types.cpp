#include "core/solver_types.hpp"

#include <cmath>
#include <numeric>

namespace robot {

void EnergyReference::consider(const SolveResult& result) noexcept {
    if (!result.respects_priority || !std::isfinite(result.energy)) return;
    if (!energy || (result.is_exact && !exact) ||
        (result.is_exact == exact && result.energy < *energy)) {
        energy = result.energy;
        exact = result.is_exact;
    }
}

std::optional<double> EnergyReference::gap_percent(double value) const noexcept {
    if (!energy || *energy <= 0.0) return std::nullopt;
    const double gap = (value - *energy) / *energy * 100.0;
    if (!std::isfinite(gap)) return std::nullopt;
    return gap;
}

DistanceMatrix DistanceMatrix::build(const ProblemInstance& inst) {
    DistanceMatrix dm;
    dm.n_ = static_cast<int>(inst.points.size());
    dm.stride_ = dm.n_ + 1;
    dm.data_.assign(static_cast<std::size_t>(dm.stride_) * static_cast<std::size_t>(dm.stride_), 0.0);

    for (int i = 0; i < dm.n_; ++i) {
        const Point& pi = inst.points[static_cast<std::size_t>(i)];
        for (int j = i + 1; j < dm.n_; ++j) {
            const Point& pj = inst.points[static_cast<std::size_t>(j)];
            const double d = distance(pi, pj);
            dm.data_[static_cast<std::size_t>(i) * dm.stride_ + j] = d;
            dm.data_[static_cast<std::size_t>(j) * dm.stride_ + i] = d;
        }
        const double do_val = distance_from_origin(pi);
        dm.data_[static_cast<std::size_t>(i) * dm.stride_ + dm.n_] = do_val;
        dm.data_[static_cast<std::size_t>(dm.n_) * dm.stride_ + i] = do_val;
    }
    return dm;
}

void partition_points(
    const ProblemInstance& inst,
    const SolveOptions& opts,
    std::vector<bool>& out_flags,
    std::vector<int>& out_priority,
    std::vector<int>& out_normal
) {
    const int n = static_cast<int>(inst.points.size());
    out_priority.clear();
    out_normal.clear();

    if (!opts.use_priority) {
        out_flags.assign(static_cast<std::size_t>(n), false);
        out_normal.resize(static_cast<std::size_t>(n));
        std::iota(out_normal.begin(), out_normal.end(), 0);
        return;
    }

    out_flags = effective_priority_flags(inst, opts.priority_mode, opts.weight_threshold);
    for (int i = 0; i < n; ++i) {
        if (out_flags[static_cast<std::size_t>(i)]) {
            out_priority.push_back(i);
        } else {
            out_normal.push_back(i);
        }
    }
}

} // namespace robot
