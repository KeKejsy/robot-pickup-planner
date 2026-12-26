#pragma once

#include <cstddef>
#include <string>
#include <vector>

namespace robot {

struct Point {
    int id = 0;
    double x = 0.0;
    double y = 0.0;
    double weight = 0.0;
    bool priority = false;
};

struct ProblemInstance {
    double w_base = 10.0;
    std::string description;
    std::vector<Point> points;
};

enum class PriorityMode {
    Manual,
    Threshold,
    Both,
};

// Euclidean distance between two coordinates.
double distance(double x1, double y1, double x2, double y2) noexcept;
double distance(const Point& a, const Point& b) noexcept;
double distance_from_origin(const Point& p) noexcept;

// Computes total energy for route given as 0-based indices into inst.points.
// Robot starts at (0,0) with w_base, picks each item in order, and returns to (0,0).
// Throws std::invalid_argument if route is not a valid permutation of [0, N).
double compute_energy(const ProblemInstance& inst, const std::vector<int>& route);

// Determines effective priority flags under the chosen mode.
std::vector<bool> effective_priority_flags(
    const ProblemInstance& inst,
    PriorityMode mode,
    double weight_threshold = 0.0
);

// Validates that every priority point appears before every non-priority point.
bool satisfies_priority_constraint(
    const std::vector<int>& route,
    const std::vector<bool>& is_priority
);

// Reject scenes whose route costs could overflow the solver arithmetic.
void validate_energy_range(const ProblemInstance& inst);

// CSV I/O supporting optional `# W_base=..., desc=...` comment line
// and header `id,x,y,weight,priority`.
ProblemInstance load_csv(const std::string& path);
void save_csv(const std::string& path, const ProblemInstance& inst);

} // namespace robot
