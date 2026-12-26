#include "core/problem.hpp"
#include "core/input.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

namespace robot {
namespace {

std::string trim(const std::string& s) {
    std::size_t first = 0;
    while (first < s.size() && std::isspace(static_cast<unsigned char>(s[first]))) {
        ++first;
    }
    std::size_t last = s.size();
    while (last > first && std::isspace(static_cast<unsigned char>(s[last - 1]))) {
        --last;
    }
    return s.substr(first, last - first);
}

std::vector<std::string> split_csv_line(const std::string& line) {
    std::vector<std::string> tokens;
    std::stringstream ss(line);
    std::string field;
    while (std::getline(ss, field, ',')) {
        tokens.push_back(trim(field));
    }
    if (!line.empty() && line.back() == ',') {
        tokens.emplace_back();
    }
    return tokens;
}

void parse_comment_metadata(const std::string& comment_body, ProblemInstance& inst) {
    for (const std::string& part : split_csv_line(comment_body)) {
        const std::size_t eq = part.find('=');
        if (eq == std::string::npos) {
            continue;
        }
        const std::string key = trim(part.substr(0, eq));
        const std::string val = trim(part.substr(eq + 1));
        if (key == "W_base" || key == "w_base") {
            inst.w_base = parse_number<double>(val, "CSV W_base", 0.0);
        } else if (key == "desc" || key == "description") {
            inst.description = val;
        }
    }
}

void strip_utf8_bom(std::string& line) {
    if (line.size() >= 3 &&
        static_cast<unsigned char>(line[0]) == 0xEF &&
        static_cast<unsigned char>(line[1]) == 0xBB &&
        static_cast<unsigned char>(line[2]) == 0xBF) {
        line.erase(0, 3);
    }
}

std::ifstream open_ifstream_utf8_aware(const std::string& path) {
    std::ifstream ifs(std::filesystem::path(std::u8string(
        reinterpret_cast<const char8_t*>(path.data()),
        reinterpret_cast<const char8_t*>(path.data() + path.size())
    )));
    if (ifs.is_open()) {
        return ifs;
    }
    return std::ifstream(path);
}

std::ofstream open_ofstream_utf8_aware(const std::string& path) {
    std::ofstream ofs(std::filesystem::path(std::u8string(
        reinterpret_cast<const char8_t*>(path.data()),
        reinterpret_cast<const char8_t*>(path.data() + path.size())
    )));
    if (ofs.is_open()) {
        return ofs;
    }
    return std::ofstream(path);
}

} // namespace

double distance(double x1, double y1, double x2, double y2) noexcept {
    return std::hypot(x2 - x1, y2 - y1);
}

double distance(const Point& a, const Point& b) noexcept {
    return distance(a.x, a.y, b.x, b.y);
}

double distance_from_origin(const Point& p) noexcept {
    return std::hypot(p.x, p.y);
}

double compute_energy(const ProblemInstance& inst, const std::vector<int>& route) {
    const std::size_t n = inst.points.size();
    if (route.size() != n) {
        throw std::invalid_argument("Route length must equal number of points.");
    }
    if (n == 0) {
        return 0.0;
    }

    std::vector<bool> seen(n, false);
    double carried = inst.w_base;
    double total = 0.0;
    double cur_x = 0.0;
    double cur_y = 0.0;

    for (int idx : route) {
        if (idx < 0 || static_cast<std::size_t>(idx) >= n) {
            throw std::invalid_argument("Route contains out-of-range point index.");
        }
        const std::size_t u = static_cast<std::size_t>(idx);
        if (seen[u]) {
            throw std::invalid_argument("Route contains duplicate point index.");
        }
        seen[u] = true;

        const Point& p = inst.points[u];
        total += distance(cur_x, cur_y, p.x, p.y) * carried;
        carried += p.weight;
        cur_x = p.x;
        cur_y = p.y;
    }

    // Return to origin carrying all picked items.
    total += distance(cur_x, cur_y, 0.0, 0.0) * carried;
    return total;
}

std::vector<bool> effective_priority_flags(
    const ProblemInstance& inst,
    PriorityMode mode,
    double weight_threshold
) {
    std::vector<bool> flags(inst.points.size(), false);
    for (std::size_t i = 0; i < inst.points.size(); ++i) {
        const bool manual = inst.points[i].priority;
        const bool by_weight = inst.points[i].weight >= weight_threshold;
        switch (mode) {
            case PriorityMode::Manual:
                flags[i] = manual;
                break;
            case PriorityMode::Threshold:
                flags[i] = by_weight;
                break;
            case PriorityMode::Both:
                flags[i] = manual || by_weight;
                break;
        }
    }
    return flags;
}

bool satisfies_priority_constraint(
    const std::vector<int>& route,
    const std::vector<bool>& is_priority
) {
    bool seen_normal = false;
    for (int idx : route) {
        if (idx < 0 || static_cast<std::size_t>(idx) >= is_priority.size()) {
            return false;
        }
        if (is_priority[static_cast<std::size_t>(idx)]) {
            if (seen_normal) {
                return false;
            }
        } else {
            seen_normal = true;
        }
    }
    return true;
}

void validate_energy_range(const ProblemInstance& inst) {
    double max_radius = 0.0;
    double load = inst.w_base;
    for (const auto& point : inst.points) {
        max_radius = std::max(max_radius, distance_from_origin(point));
        load += point.weight;
    }
    const auto max_length = 2.0 * max_radius * static_cast<double>(inst.points.size());
    if (!std::isfinite(max_length) || !std::isfinite(load) || !std::isfinite(max_length * load)) {
        throw std::invalid_argument("Coordinates or loads exceed the energy calculation range.");
    }
}

ProblemInstance load_csv(const std::string& path) {
    std::ifstream ifs = open_ifstream_utf8_aware(path);
    if (!ifs.is_open()) {
        throw std::runtime_error("Failed to open CSV file: " + path);
    }

    ProblemInstance inst;
    std::string line;
    bool header_seen = false;
    std::size_t line_no = 0;
    std::unordered_map<int, std::size_t> seen_ids;

    while (std::getline(ifs, line)) {
        ++line_no;
        if (line_no == 1) {
            strip_utf8_bom(line);
        }
        const std::string trimmed = trim(line);
        if (trimmed.empty()) {
            continue;
        }
        const std::string where = "CSV line " + std::to_string(line_no);
        if (trimmed[0] == '#') {
            try {
                parse_comment_metadata(trimmed.substr(1), inst);
            } catch (const std::invalid_argument& ex) {
                throw std::invalid_argument(where + ": " + ex.what());
            }
            continue;
        }

        const auto cols = split_csv_line(trimmed);
        if (cols.size() != 4 && cols.size() != 5) {
            throw std::invalid_argument(where + " must have 4 or 5 columns.");
        }
        if (!header_seen && inst.points.empty() && cols[0] == "id") {
            if (cols[1] != "x" || cols[2] != "y" || cols[3] != "weight" ||
                (cols.size() == 5 && cols[4] != "priority")) {
                throw std::invalid_argument(where + " has an invalid header.");
            }
            header_seen = true;
            continue;
        }

        Point p;
        p.id = parse_number<int>(cols[0], where + " id");
        const auto [id_it, id_inserted] = seen_ids.emplace(p.id, line_no);
        if (!id_inserted) {
            throw std::invalid_argument(
                "CSV line " + std::to_string(line_no) + " has duplicate point id " +
                std::to_string(p.id) + " (first seen on line " + std::to_string(id_it->second) + ")."
            );
        }
        p.x = parse_number<double>(cols[1], where + " x");
        p.y = parse_number<double>(cols[2], where + " y");
        p.weight = parse_number<double>(cols[3], where + " weight", 0.0);
        if (cols.size() == 5 && !cols[4].empty()) {
            p.priority = parse_number<int>(cols[4], where + " priority", 0, 1) == 1;
        }
        inst.points.push_back(p);
    }
    if (ifs.bad()) throw std::runtime_error("Failed to read CSV file: " + path);
    if (inst.points.empty()) throw std::invalid_argument("No points in CSV file: " + path);

    validate_energy_range(inst);
    return inst;
}

void save_csv(const std::string& path, const ProblemInstance& inst) {
    std::ofstream ofs = open_ofstream_utf8_aware(path);
    if (!ofs.is_open()) {
        throw std::runtime_error("Failed to open CSV file for writing: " + path);
    }

    ofs << std::setprecision(10);
    ofs << "# W_base=" << inst.w_base;
    if (!inst.description.empty()) {
        ofs << ", desc=" << inst.description;
    }
    ofs << '\n';
    ofs << "id,x,y,weight,priority\n";
    for (const Point& p : inst.points) {
        ofs << p.id << ',' << p.x << ',' << p.y << ',' << p.weight << ','
            << (p.priority ? 1 : 0) << '\n';
    }
}

} // namespace robot
