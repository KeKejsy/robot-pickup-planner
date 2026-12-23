#include "core/convergence.hpp"

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <format>
#include <stdexcept>

namespace robot {

std::string convergence_header(
    const std::string& source, const std::string& input, const ProblemInstance& inst,
    const SolveOptions& opts, const SAOptions& requested_sa, const GAOptions& requested_ga
) {
    const auto sa = effective_sa_options(requested_sa);
    const auto ga = effective_ga_options(requested_ga);
    const char* mode = !opts.use_priority ? "none"
        : opts.priority_mode == PriorityMode::Manual ? "manual"
        : opts.priority_mode == PriorityMode::Threshold ? "threshold" : "both";
    return std::format(
        "# source={}, input={}, N={}, W_base={}, priority_mode={}, threshold={}\n"
        "# sa_seed={}, sa_iters={}, sa_restarts={}, sa_polish={:d}\n"
        "# ga_seed={}, ga_pop={}, ga_gens={}, ga_ls={:d}, ga_ls_budget={}, ga_ls_prob={}\n",
        source, input, inst.points.size(), inst.w_base, mode, opts.weight_threshold,
        sa.seed, sa.iterations, sa.restarts, sa.polish_best,
        ga.seed, ga.population_size, ga.generations, ga.memetic_local_search,
        ga.local_search_budget, ga.local_search_prob
    );
}

void export_convergence_csv(
    const std::string& path, const std::string& header,
    const std::vector<const SolveResult*>& results
) {
    const std::filesystem::path file(path);
    if (file.has_parent_path()) {
        std::filesystem::create_directories(file.parent_path());
    }
    std::ofstream out(file);
    if (!out) {
        throw std::runtime_error("Failed to open convergence CSV: " + path);
    }
    out << header << "algorithm,iteration,elapsed_ms,current_energy,best_energy\n";
    out << std::fixed << std::setprecision(6);
    for (const auto* result : results) {
        for (const auto& pt : result->convergence) {
            out << '"' << result->algorithm << "\"," << pt.iteration << ','
                << pt.elapsed_ms << ',' << pt.current_energy << ',' << pt.best_energy << '\n';
        }
    }
    out.close();
    if (!out) {
        throw std::runtime_error("Failed to write convergence CSV: " + path);
    }
}

} // namespace robot
