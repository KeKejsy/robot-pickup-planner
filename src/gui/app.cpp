#include "gui/app.hpp"

#include "core/bitmask_dp.hpp"
#include "core/benchmark.hpp"
#include "core/convergence.hpp"
#include "core/exact_solver.hpp"
#include "core/heuristic.hpp"
#include "core/resources.hpp"

#include <limits>

#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <format>
#include <iomanip>
#include <numeric>
#include <random>
#include <sstream>
#include <vector>

namespace robot::gui {
namespace {

void copy_to_buf(char* dst, std::size_t cap, const std::string& s) {
    std::snprintf(dst, cap, "%s", s.c_str());
}

// SA samples are nonuniform. Hold the last observed value until the next sample.
// A final polish may share the last generation index and produce a vertical step.
void draw_convergence(const SolverEntry& entry, bool by_time) {
    const auto& curve = entry.result.convergence;
    auto x_value = [by_time](const ConvergencePoint& p) {
        return by_time ? p.elapsed_ms : static_cast<double>(p.iteration);
    };
    const double xmax = x_value(curve.back());
    const auto [lo, hi] = std::minmax_element(curve.begin(), curve.end(),
        [](const auto& a, const auto& b) { return a.best_energy < b.best_energy; });
    const double range = hi->best_energy - lo->best_energy;
    const auto color = ImGui::GetColorU32(ImVec4(entry.color));
    ImGui::TextColored(ImVec4(entry.color), "%s  %.2f -> %.2f", entry.display_name.c_str(),
                       curve.front().best_energy, curve.back().best_energy);
    const ImVec2 pos = ImGui::GetCursorScreenPos();
    const float width = std::max(12.0f, ImGui::GetContentRegionAvail().x);
    constexpr float height = 72.0f;
    ImGui::Dummy({width, height});
    auto* draw = ImGui::GetWindowDrawList();
    draw->AddRectFilled(pos, {pos.x + width, pos.y + height}, ImGui::GetColorU32(ImGuiCol_FrameBg), 3);
    auto position = [&](const ConvergencePoint& p) {
        const double x = xmax > 0 ? x_value(p) / xmax : 0.0;
        const double y = range > 0 ? (hi->best_energy - p.best_energy) / range : 0.5;
        return ImVec2(pos.x + 4 + (width - 8) * x, pos.y + 4 + (height - 8) * y);
    };
    ImVec2 prev = position(curve.front());
    const auto* sample = &curve.front();
    for (const auto& pt : curve) {
        const ImVec2 cur = position(pt);
        draw->AddLine(prev, {cur.x, prev.y}, color, 1.8f);
        draw->AddLine({cur.x, prev.y}, cur, color, 1.8f);
        if (cur.x <= ImGui::GetMousePos().x) sample = &pt;
        prev = cur;
    }
    draw->AddCircleFilled(prev, 2.5f, color);
    if (ImGui::IsItemHovered()) {
        ImGui::SetTooltip("迭代 %llu   %.3f ms   能耗 %.4f",
            static_cast<unsigned long long>(sample->iteration), sample->elapsed_ms, sample->best_energy);
    }
    const auto label = by_time ? std::format("{:.2f} ms", xmax) : std::format("{} 次迭代", curve.back().iteration);
    ImGui::TextDisabled("0");
    ImGui::SameLine(width - ImGui::CalcTextSize(label.c_str()).x);
    ImGui::TextDisabled("%s", label.c_str());
}

} // namespace

RobotGuiApp::RobotGuiApp() {
    init_solver_entries();
    scan_csv_presets();
    sa_opts_.iterations = 80000;
    sa_opts_.restarts = 3;
    ga_opts_.population_size = 48;
    ga_opts_.generations = 80;
    ga_opts_.local_search_budget = 8;
}

void RobotGuiApp::apply_theme() {
    ImGui::StyleColorsDark();
    ImGuiStyle& style = ImGui::GetStyle();
    style.WindowRounding = 0.0f;
    style.FrameRounding = 4.0f;
    style.GrabRounding = 4.0f;
    style.TabRounding = 4.0f;
    style.FramePadding = {8.0f, 5.0f};
    style.ItemSpacing = {8.0f, 6.0f};
    auto& c = style.Colors;
    c[ImGuiCol_WindowBg] = ImVec4(0.09f, 0.11f, 0.15f, 1.0f);
    c[ImGuiCol_FrameBg] = ImVec4(0.15f, 0.18f, 0.24f, 1.0f);
    c[ImGuiCol_Button] = ImVec4(0.20f, 0.36f, 0.58f, 1.0f);
    c[ImGuiCol_ButtonHovered] = ImVec4(0.27f, 0.46f, 0.72f, 1.0f);
    c[ImGuiCol_ButtonActive] = ImVec4(0.16f, 0.30f, 0.50f, 1.0f);
    c[ImGuiCol_Header] = ImVec4(0.19f, 0.27f, 0.38f, 1.0f);
    c[ImGuiCol_Tab] = ImVec4(0.14f, 0.17f, 0.23f, 1.0f);
    c[ImGuiCol_TabSelected] = ImVec4(0.22f, 0.40f, 0.64f, 1.0f);
}

void RobotGuiApp::init_solver_entries() {
    solvers_ = {
        {"brute", "穷举 (BruteForce)", false, false, false, {}, 0.0, sf::Color(244, 114, 182)},
        {"backtrack_warm", "回溯剪枝 (Backtrack)", false, false, false, {}, 0.0, sf::Color(192, 132, 252)},
        {"dp", "状压 DP (BitmaskDP)", true, false, false, {}, 0.0, sf::Color(52, 211, 153)},
        {"nn", "最近邻 (NN)", false, false, false, {}, 0.0, sf::Color(148, 163, 184)},
        {"nn_2opt", "最近邻 + 2-opt", true, false, false, {}, 0.0, sf::Color(96, 165, 250)},
        {"hl", "最重最后 (HeaviestLast)", false, false, false, {}, 0.0, sf::Color(251, 146, 60)},
        {"hl_2opt", "最重最后 + 2-opt", false, false, false, {}, 0.0, sf::Color(249, 115, 22)},
        {"wn_2opt", "载重感知贪心 + 2-opt", false, false, false, {}, 0.0, sf::Color(45, 212, 191)},
        {"ci_2opt", "最小增量插入 + 2-opt", false, false, false, {}, 0.0, sf::Color(163, 230, 53)},
        {"multi_2opt", "多贪心最佳 + 2-opt", true, false, false, {}, 0.0, sf::Color(56, 189, 248)},
        {"sa", "模拟退火 (SA)", true, false, false, {}, 0.0, sf::Color(251, 191, 36)},
        {"ga", "混合遗传 (MemeticGA)", false, false, false, {}, 0.0, sf::Color(248, 113, 113)},
    };
}

void RobotGuiApp::scan_csv_presets() {
    csv_presets_.clear();
    const auto data_root = resource_root() / "data";
    if (!std::filesystem::exists(data_root)) {
        return;
    }
    for (const auto& entry : std::filesystem::recursive_directory_iterator(data_root)) {
        if (entry.is_regular_file() && entry.path().extension() == ".csv") {
            csv_presets_.push_back(entry.path().lexically_relative(resource_root()).generic_string());
        }
    }
    std::sort(csv_presets_.begin(), csv_presets_.end());
}

bool RobotGuiApp::load_initial_file(const std::string& path) {
    try {
        // Parse and validate the entire file before touching the current scene or its results.
        if (path.size() >= sizeof(csv_path_buf_)) throw std::invalid_argument("CSV path too long");
        auto next = load_csv(path);
        const double limit = std::numeric_limits<float>::max() / 4.0;
        if (next.w_base > limit || std::any_of(next.points.begin(), next.points.end(), [limit](const Point& p) {
                return std::abs(p.x) > limit || std::abs(p.y) > limit || p.weight > limit;
            })) {
            throw std::invalid_argument("Values exceed the GUI display range");
        }
        inst_ = std::move(next);
        clear_results();
        scene_source_ = path;
        copy_to_buf(csv_path_buf_, sizeof(csv_path_buf_), path);
        selected_preset_idx_ = -1;
        selected_idx_ = hovered_idx_ = dragging_idx_ = -1;
        moved_while_drag_ = false;
        needs_fit_ = true;
        render_opts_.show_labels = (inst_.points.size() <= 40);
        render_opts_.show_order_badges = (inst_.points.size() <= 60);
        status_msg_ = "已加载: " + path + " (N=" + std::to_string(inst_.points.size()) + ")";
        return true;
    } catch (const std::exception& ex) {
        status_msg_ = std::string("加载失败，场景未更改: ") + ex.what();
        return false;
    }
}

void RobotGuiApp::run_default_demo_solve() {
    // Select DP (if fits), MultiGreedy+2opt, and SA for an instant showcase.
    const auto flags = current_priority_flags();
    const int p = static_cast<int>(std::count(flags.begin(), flags.end(), true));
    const int n = static_cast<int>(inst_.points.size());
    for (auto& e : solvers_) {
        if (e.id == "dp") {
            e.selected = (n <= 18) || (p > 0 && p < n && estimate_bitmask_dp_bytes(n, p) <= 128ull * 1024ull * 1024ull);
        } else if (e.id == "nn" || e.id == "multi_2opt" || e.id == "sa") {
            e.selected = true;
        } else {
            e.selected = false;
        }
    }
    run_selected_solvers();
    // Overlay NN route alongside best primary route for visual contrast.
    for (auto& e : solvers_) {
        if (e.id == "nn" && e.enabled) {
            e.show_overlay = true;
        }
    }
}

void RobotGuiApp::clear_results() {
    solved_header_.clear();
    for (auto& e : solvers_) {
        e.enabled = false;
        e.show_overlay = false;
        e.result = {};
        e.spearman_rho = 0.0;
    }
    primary_result_idx_ = -1;
    reference_ = {};
    has_penalty_compare_ = false;
    anim_playing_ = false;
    anim_visible_ = false;
    anim_progress_ = 0.0;
}

void RobotGuiApp::mark_scene_edited() {
    scene_source_ = "<unsaved>";
    clear_results();
}

SolveOptions RobotGuiApp::current_solve_options() const noexcept {
    SolveOptions opts;
    opts.weight_threshold = static_cast<double>(weight_threshold_);
    switch (prio_mode_ui_) {
        case 1:
            opts.use_priority = true;
            opts.priority_mode = PriorityMode::Manual;
            break;
        case 2:
            opts.use_priority = true;
            opts.priority_mode = PriorityMode::Threshold;
            break;
        case 3:
            opts.use_priority = true;
            opts.priority_mode = PriorityMode::Both;
            break;
        default:
            opts.use_priority = false;
            break;
    }
    return opts;
}

std::vector<bool> RobotGuiApp::current_priority_flags() const {
    if (prio_mode_ui_ == 0) {
        return std::vector<bool>(inst_.points.size(), false);
    }
    const SolveOptions opts = current_solve_options();
    return effective_priority_flags(inst_, opts.priority_mode, opts.weight_threshold);
}

void RobotGuiApp::run_selected_solvers() {
    if (inst_.points.empty()) {
        status_msg_ = "请先添加或加载至少一个物品点。";
        return;
    }
    const SolveOptions opts = current_solve_options();
    const auto flags = current_priority_flags();
    const int n = static_cast<int>(inst_.points.size());
    const int p = static_cast<int>(std::count(flags.begin(), flags.end(), true));

    solved_header_ = convergence_header("gui", scene_source_, inst_, opts, sa_opts_, ga_opts_);
    int ran = 0;
    int skipped = 0;
    std::string last_err;

    for (auto& e : solvers_) {
        e.enabled = false;
        e.show_overlay = false;
        if (!e.selected) {
            continue;
        }
        try {
            if (e.id == "brute") {
                if (n > 11) { ++skipped; continue; }
                e.result = solve_brute_force(inst_, opts);
            } else if (e.id == "backtrack_warm") {
                if (n > 14) { ++skipped; continue; }
                e.result = solve_backtracking(inst_, opts, true);
            } else if (e.id == "dp") {
                if (estimate_bitmask_dp_bytes(n, p) > 512ull * 1024ull * 1024ull) { ++skipped; continue; }
                e.result = solve_bitmask_dp(inst_, opts);
            } else if (e.id == "nn") {
                e.result = solve_greedy(inst_, GreedyStrategy::NearestNeighbor, opts);
            } else if (e.id == "nn_2opt") {
                e.result = solve_greedy_2opt(inst_, GreedyStrategy::NearestNeighbor, opts);
            } else if (e.id == "hl") {
                e.result = solve_greedy(inst_, GreedyStrategy::HeaviestLast, opts);
            } else if (e.id == "hl_2opt") {
                e.result = solve_greedy_2opt(inst_, GreedyStrategy::HeaviestLast, opts);
            } else if (e.id == "wn_2opt") {
                e.result = solve_greedy_2opt(inst_, GreedyStrategy::WeightedNearest, opts);
            } else if (e.id == "ci_2opt") {
                e.result = solve_greedy_2opt(inst_, GreedyStrategy::CheapestInsertion, opts);
            } else if (e.id == "multi_2opt") {
                e.result = solve_multi_greedy_2opt(inst_, opts);
            } else if (e.id == "sa") {
                e.result = solve_simulated_annealing(inst_, opts, sa_opts_);
            } else if (e.id == "ga") {
                e.result = solve_genetic_algorithm(inst_, opts, ga_opts_);
            }
            e.spearman_rho = compute_spearman_weight_order(inst_, e.result.route);
            e.enabled = true;
            ++ran;
        } catch (const std::exception& ex) {
            ++skipped;
            last_err = ex.what();
        }
    }

    reference_ = {};
    primary_result_idx_ = -1;
    for (std::size_t i = 0; i < solvers_.size(); ++i) {
        const auto& e = solvers_[i];
        if (!e.enabled) continue;
        reference_.consider(e.result);
        if (primary_result_idx_ < 0 ||
            e.result.energy < solvers_[static_cast<std::size_t>(primary_result_idx_)].result.energy) {
            primary_result_idx_ = static_cast<int>(i);
        }
    }
    if (primary_result_idx_ >= 0) {
        solvers_[static_cast<std::size_t>(primary_result_idx_)].show_overlay = true;
    }

    anim_playing_ = false;
    anim_progress_ = 0.0;
    std::ostringstream msg;
    msg << "求解完成: 运行 " << ran << " 个算法";
    if (skipped > 0) msg << "，跳过 " << skipped << " 个（超出规模限制）";
    if (!last_err.empty()) msg << " [" << last_err << "]";
    status_msg_ = msg.str();
}

void RobotGuiApp::run_priority_penalty_compare() {
    if (inst_.points.empty()) {
        return;
    }
    SolveOptions free_opts;
    free_opts.use_priority = false;
    SolveOptions prio_opts = current_solve_options();
    if (!prio_opts.use_priority) {
        prio_opts.use_priority = true;
        prio_opts.priority_mode = PriorityMode::Manual;
    }
    const auto flags = effective_priority_flags(inst_, prio_opts.priority_mode, prio_opts.weight_threshold);
    const int n = static_cast<int>(inst_.points.size());
    const int p = static_cast<int>(std::count(flags.begin(), flags.end(), true));

    try {
        SolveResult r_free, r_prio;
        if (estimate_bitmask_dp_bytes(n, 0) <= 256ull * 1024ull * 1024ull) {
            r_free = solve_bitmask_dp(inst_, free_opts);
            r_prio = solve_bitmask_dp(inst_, prio_opts);
            penalty_algo_name_ = "状压 DP 精确解";
        } else {
            r_free = solve_simulated_annealing(inst_, free_opts, sa_opts_);
            r_prio = solve_simulated_annealing(inst_, prio_opts, sa_opts_);
            penalty_algo_name_ = "模拟退火估计 (SA)";
        }
        has_penalty_compare_ = true;
        penalty_free_energy_ = r_free.energy;
        penalty_prio_energy_ = r_prio.energy;
        penalty_prio_count_ = p;
        const auto gap = EnergyReference{r_free.energy, r_free.is_exact}.gap_percent(r_prio.energy);
        penalty_pct_ = gap ? std::format("{:+.2f}%", *gap) : "--";
        status_msg_ = "代价对比完成 (" + penalty_algo_name_ + ")  " + penalty_pct_;
    } catch (const std::exception& ex) {
        status_msg_ = std::string("对比失败: ") + ex.what();
    }
}

void RobotGuiApp::generate_random_instance(const sf::FloatRect& canvas) {
    std::mt19937 rng(static_cast<std::uint32_t>(gen_seed_));
    std::uniform_real_distribution<double> coord(-gen_coord_range_, gen_coord_range_);
    std::uniform_real_distribution<double> u01(0.0, 1.0);
    std::uniform_real_distribution<double> w_uni(1.0, 15.0);
    std::uniform_real_distribution<double> w_light(1.0, 4.0);
    std::uniform_real_distribution<double> w_heavy(14.0, 22.0);
    std::uniform_real_distribution<double> r_near(1.0, gen_coord_range_ * 0.45);
    std::uniform_real_distribution<double> r_far(gen_coord_range_ * 0.65, gen_coord_range_);
    std::uniform_real_distribution<double> angle(0.0, 6.283185307179586);

    ProblemInstance next;
    next.w_base = std::max(0.0, static_cast<double>(gen_w_base_));
    next.description = "gui_generated";
    next.points.reserve(static_cast<std::size_t>(gen_n_));

    for (int i = 0; i < gen_n_; ++i) {
        double w = 5.0;
        if (gen_weight_dist_ == 0) {
            w = w_uni(rng);
        } else if (gen_weight_dist_ == 1) {
            w = (u01(rng) < 0.8) ? w_light(rng) : w_heavy(rng);
        } else {
            w = (u01(rng) < 0.5) ? w_light(rng) : w_heavy(rng);
        }

        double x = 0.0, y = 0.0;
        if (gen_spatial_dist_ == 0) {
            x = coord(rng);
            y = coord(rng);
        } else {
            const bool heavy = (w >= 9.0);
            const double rad = (gen_spatial_dist_ == 1)
                ? (heavy ? r_near(rng) : r_far(rng))
                : (heavy ? r_far(rng) : r_near(rng));
            const double theta = angle(rng);
            x = rad * std::cos(theta);
            y = rad * std::sin(theta);
        }

        next.points.push_back({
            i + 1,
            std::round(x * 100.0) / 100.0,
            std::round(y * 100.0) / 100.0,
            std::round(w * 100.0) / 100.0,
            u01(rng) < gen_prio_ratio_,
        });
    }

    inst_ = std::move(next);
    selected_idx_ = -1;
    clear_results();
    scene_source_ = std::format(
        "<generated>, scene_seed={}, coord_range={}, weight_dist={}, spatial_dist={}, priority_ratio={}",
        gen_seed_, gen_coord_range_, gen_weight_dist_, gen_spatial_dist_, gen_prio_ratio_
    );
    camera_.fit_to_instance(inst_, canvas);
    render_opts_.show_labels = (inst_.points.size() <= 40);
    render_opts_.show_order_badges = (inst_.points.size() <= 60);
    status_msg_ = "已生成随机点集 (N=" + std::to_string(inst_.points.size()) +
                  ", seed=" + std::to_string(gen_seed_) + ")";
}

int RobotGuiApp::next_point_id() const noexcept {
    int mx = 0;
    for (const auto& p : inst_.points) mx = std::max(mx, p.id);
    if (mx != std::numeric_limits<int>::max()) return mx + 1;
    int id = 1;
    while (std::any_of(inst_.points.begin(), inst_.points.end(),
                       [id](const Point& p) { return p.id == id; })) ++id;
    return id;
}

void RobotGuiApp::add_point_at(double wx, double wy) {
    Point p;
    p.id = next_point_id();
    p.x = std::round(wx * 100.0) / 100.0;
    p.y = std::round(wy * 100.0) / 100.0;
    p.weight = std::max(0.0, static_cast<double>(new_point_weight_));
    p.priority = new_point_priority_;
    inst_.points.push_back(p);
    selected_idx_ = static_cast<int>(inst_.points.size()) - 1;
    mark_scene_edited();
    status_msg_ = "已添加点 #" + std::to_string(p.id);
}

void RobotGuiApp::delete_point(int idx) {
    if (idx < 0 || static_cast<std::size_t>(idx) >= inst_.points.size()) {
        return;
    }
    const int id = inst_.points[static_cast<std::size_t>(idx)].id;
    inst_.points.erase(inst_.points.begin() + idx);
    selected_idx_ = -1;
    hovered_idx_ = -1;
    dragging_idx_ = -1;
    mark_scene_edited();
    status_msg_ = "已删除点 #" + std::to_string(id);
}

int RobotGuiApp::hit_test_point(float sx, float sy, const sf::FloatRect& canvas) const {
    int best = -1;
    float best_d2 = 16.0f * 16.0f;
    for (std::size_t i = 0; i < inst_.points.size(); ++i) {
        const auto& p = inst_.points[i];
        const sf::Vector2f pos = camera_.world_to_screen(p.x, p.y, canvas);
        const float dx = sx - pos.x;
        const float dy = sy - pos.y;
        const float d2 = dx * dx + dy * dy;
        if (d2 <= best_d2) {
            best_d2 = d2;
            best = static_cast<int>(i);
        }
    }
    return best;
}

void RobotGuiApp::handle_event(const sf::Event& event, const sf::FloatRect& canvas) {
    const bool imgui_mouse = ImGui::GetIO().WantCaptureMouse;

    if (const auto* wheel = event.getIf<sf::Event::MouseWheelScrolled>()) {
        if (!imgui_mouse && canvas.contains({static_cast<float>(wheel->position.x), static_cast<float>(wheel->position.y)})) {
            const float mx = static_cast<float>(wheel->position.x);
            const float my = static_cast<float>(wheel->position.y);
            const sf::Vector2<double> before = camera_.screen_to_world(mx, my, canvas);
            const double factor = (wheel->delta > 0.0f) ? 1.15 : (1.0 / 1.15);
            camera_.pixels_per_unit = std::clamp(camera_.pixels_per_unit * factor, 2.0, 220.0);
            const sf::Vector2<double> after = camera_.screen_to_world(mx, my, canvas);
            camera_.center_x += (before.x - after.x);
            camera_.center_y += (before.y - after.y);
        }
        return;
    }

    if (const auto* mb = event.getIf<sf::Event::MouseButtonPressed>()) {
        const sf::Vector2f mp{static_cast<float>(mb->position.x), static_cast<float>(mb->position.y)};
        if (imgui_mouse || !canvas.contains(mp)) {
            return;
        }
        last_mouse_pos_ = mp;
        press_mouse_pos_ = mp;
        moved_while_drag_ = false;
        const int hit = hit_test_point(mp.x, mp.y, canvas);

        if (mb->button == sf::Mouse::Button::Middle ||
            (mb->button == sf::Mouse::Button::Left && sf::Keyboard::isKeyPressed(sf::Keyboard::Key::Space))) {
            panning_ = true;
            return;
        }
        if (mb->button == sf::Mouse::Button::Left) {
            if (hit >= 0) {
                selected_idx_ = hit;
                dragging_idx_ = hit;
            } else {
                const sf::Vector2<double> wp = camera_.screen_to_world(mp.x, mp.y, canvas);
                add_point_at(wp.x, wp.y);
            }
            return;
        }
        if (mb->button == sf::Mouse::Button::Right && hit >= 0) {
            if (sf::Keyboard::isKeyPressed(sf::Keyboard::Key::LShift) ||
                sf::Keyboard::isKeyPressed(sf::Keyboard::Key::RShift)) {
                delete_point(hit);
            } else {
                auto& p = inst_.points[static_cast<std::size_t>(hit)];
                p.priority = !p.priority;
                if (prio_mode_ui_ == 0) prio_mode_ui_ = 1;
                mark_scene_edited();
                status_msg_ = "已切换点 #" + std::to_string(p.id) + " 优先标记";
            }
        }
        return;
    }

    if (const auto* mr = event.getIf<sf::Event::MouseButtonReleased>()) {
        if (mr->button == sf::Mouse::Button::Middle) {
            panning_ = false;
        }
        if (mr->button == sf::Mouse::Button::Left) {
            panning_ = false;
            if (dragging_idx_ >= 0 && moved_while_drag_) {
                mark_scene_edited();
                status_msg_ = "已移动点位，请重新求解。";
            }
            dragging_idx_ = -1;
        }
        return;
    }

    if (const auto* mm = event.getIf<sf::Event::MouseMoved>()) {
        const sf::Vector2f mp{static_cast<float>(mm->position.x), static_cast<float>(mm->position.y)};
        if (panning_) {
            const sf::Vector2f delta = mp - last_mouse_pos_;
            camera_.center_x -= static_cast<double>(delta.x) / camera_.pixels_per_unit;
            camera_.center_y += static_cast<double>(delta.y) / camera_.pixels_per_unit;
        } else if (dragging_idx_ >= 0) {
            if (std::hypot(mp.x - press_mouse_pos_.x, mp.y - press_mouse_pos_.y) > 3.0f) {
                moved_while_drag_ = true;
            }
            if (moved_while_drag_) {
                const sf::Vector2<double> wp = camera_.screen_to_world(mp.x, mp.y, canvas);
                auto& p = inst_.points[static_cast<std::size_t>(dragging_idx_)];
                p.x = std::round(wp.x * 100.0) / 100.0;
                p.y = std::round(wp.y * 100.0) / 100.0;
            }
        } else if (!imgui_mouse && canvas.contains(mp)) {
            hovered_idx_ = hit_test_point(mp.x, mp.y, canvas);
        } else {
            hovered_idx_ = -1;
        }
        last_mouse_pos_ = mp;
    }
}

void RobotGuiApp::update(float dt, const sf::FloatRect& canvas) {
    if (needs_fit_) {
        camera_.fit_to_instance(inst_, canvas);
        needs_fit_ = false;
    }

    if (anim_playing_ && primary_result_idx_ >= 0) {
        const auto& primary = solvers_[static_cast<std::size_t>(primary_result_idx_)];
        if (primary.enabled && !primary.result.route.empty()) {
            const double max_prog = static_cast<double>(primary.result.route.size() + 1);
            anim_progress_ += static_cast<double>(dt) * static_cast<double>(anim_speed_);
            if (anim_progress_ >= max_prog) {
                anim_progress_ = max_prog;
                anim_playing_ = false;
            }
        } else {
            anim_playing_ = false;
        }
    }
}

std::vector<OverlayRoute> RobotGuiApp::build_overlay_routes() const {
    std::vector<OverlayRoute> overlays;
    for (std::size_t i = 0; i < solvers_.size(); ++i) {
        const auto& e = solvers_[i];
        if (!e.enabled) continue;
        const bool is_prim = (static_cast<int>(i) == primary_result_idx_);
        if (!is_prim && !e.show_overlay) continue;
        overlays.push_back({&e.result, e.color, is_prim});
    }
    return overlays;
}

void RobotGuiApp::render(sf::RenderWindow& window, const sf::FloatRect& canvas, const sf::Font* font) {
    const auto flags = current_priority_flags();
    render_opts_.hovered_index = hovered_idx_;
    render_opts_.selected_index = selected_idx_;
    render_opts_.anim_active = anim_visible_ && primary_result_idx_ >= 0 &&
                               solvers_[static_cast<std::size_t>(primary_result_idx_)].enabled;
    if (render_opts_.anim_active) {
        const auto& pr = solvers_[static_cast<std::size_t>(primary_result_idx_)].result;
        render_opts_.anim_edge_progress = anim_progress_;
        render_opts_.anim_total_energy = pr.energy;
        (void)CanvasRenderer::compute_anim_position(
            inst_, pr.route, anim_progress_, camera_, canvas,
            render_opts_.anim_picked_count, render_opts_.anim_current_load, render_opts_.anim_current_energy
        );
    }

    renderer_.render(window, canvas, camera_, inst_, flags, build_overlay_routes(), render_opts_, font);
}

void RobotGuiApp::draw_side_panel(const sf::FloatRect& panel_rect, const sf::FloatRect& canvas) {
    ImGui::SetNextWindowPos(panel_rect.position, ImGuiCond_Always);
    ImGui::SetNextWindowSize(panel_rect.size, ImGuiCond_Always);
    ImGui::Begin(
        "机器人抓物路径规划",
        nullptr,
        ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse
    );

    const auto flags = current_priority_flags();
    int n = static_cast<int>(inst_.points.size());
    const int p_cnt = static_cast<int>(std::count(flags.begin(), flags.end(), true));
    double total_w = 0.0;
    for (const auto& pt : inst_.points) total_w += pt.weight;

    ImGui::Text("点数 N=%d | 优先点 P=%d | 总货重 %.2f kg", n, p_cnt, total_w);
    ImGui::TextColored(ImVec4(0.55f, 0.85f, 0.72f, 1.0f), "%s", status_msg_.c_str());
    ImGui::Separator();

    if (ImGui::BeginTabBar("MainTabs")) {
        const ImGuiTabItemFlags t0_flags = (pending_tab_ == 0) ? ImGuiTabItemFlags_SetSelected : ImGuiTabItemFlags_None;
        const ImGuiTabItemFlags t1_flags = (pending_tab_ == 1) ? ImGuiTabItemFlags_SetSelected : ImGuiTabItemFlags_None;
        const ImGuiTabItemFlags t2_flags = (pending_tab_ == 2) ? ImGuiTabItemFlags_SetSelected : ImGuiTabItemFlags_None;
        pending_tab_ = -1;
        // -------------------------------------------------------------------
        // Tab 1: 场景与编辑
        // -------------------------------------------------------------------
        if (ImGui::BeginTabItem("场景与编辑", nullptr, t0_flags)) {
            ImGui::PushItemWidth(panel_rect.size.x * 0.54f);
            ImGui::TextUnformatted("CSV 文件读写");
            if (!csv_presets_.empty()) {
                const char* preview = (selected_preset_idx_ >= 0 && selected_preset_idx_ < static_cast<int>(csv_presets_.size()))
                    ? csv_presets_[static_cast<std::size_t>(selected_preset_idx_)].c_str()
                    : "选择内置预设...";
                if (ImGui::BeginCombo("##presets", preview)) {
                    for (int i = 0; i < static_cast<int>(csv_presets_.size()); ++i) {
                        const bool is_sel = (selected_preset_idx_ == i);
                        if (ImGui::Selectable(csv_presets_[static_cast<std::size_t>(i)].c_str(), is_sel)) {
                            if (load_initial_file(bundled_path(csv_presets_[static_cast<std::size_t>(i)]))) {
                                selected_preset_idx_ = i;
                            }
                        }
                    }
                    ImGui::EndCombo();
                }
            }
            ImGui::InputText("##csv_path", csv_path_buf_, sizeof(csv_path_buf_));
            if (ImGui::Button("加载 CSV")) {
                load_initial_file(csv_path_buf_);
            }
            ImGui::SameLine();
            if (ImGui::Button("保存 CSV")) {
                try {
                    save_csv(csv_path_buf_, inst_);
                    scene_source_ = csv_path_buf_;
                    status_msg_ = std::string("已保存至: ") + csv_path_buf_;
                    scan_csv_presets();
                } catch (const std::exception& ex) {
                    status_msg_ = std::string("保存失败: ") + ex.what();
                }
            }
            ImGui::SameLine();
            if (ImGui::Button("清空点集")) {
                inst_.points.clear();
                selected_idx_ = -1;
                mark_scene_edited();
                status_msg_ = "已清空全部点。";
            }

            ImGui::Separator();
            float wb = static_cast<float>(inst_.w_base);
            if (ImGui::InputFloat("自重 W_base (kg)", &wb, 1.0f, 5.0f, "%.2f") && std::isfinite(wb)) {
                inst_.w_base = std::max(0.0, static_cast<double>(wb));
                mark_scene_edited();
                status_msg_ = "机器人自重已变化，请重新求解。";
            }

            ImGui::Separator();
            ImGui::TextUnformatted("优先点约束");
            const char* prio_modes[] = {"禁用约束", "仅手动标记", "仅重量阈值 w0", "手动 + 阈值并集"};
            bool constraints_changed = ImGui::Combo("约束模式", &prio_mode_ui_, prio_modes, 4);
            if (prio_mode_ui_ == 2 || prio_mode_ui_ == 3) {
                constraints_changed |= ImGui::SliderFloat("重量阈值 w0 (kg)", &weight_threshold_, 0.0f, 30.0f, "%.2f", ImGuiSliderFlags_AlwaysClamp);
            }
            if (constraints_changed) {
                clear_results();
                status_msg_ = "优先点约束已变化，请重新求解。";
            }
            n = static_cast<int>(inst_.points.size());
            ImGui::InputInt("Top-K 最重", &top_k_heavy_);
            top_k_heavy_ = std::clamp(top_k_heavy_, 1, std::max(1, n));
            if (ImGui::Button("标最重K个为优先")) {
                std::vector<int> order(static_cast<std::size_t>(n));
                std::iota(order.begin(), order.end(), 0);
                std::sort(order.begin(), order.end(), [&](int a, int b) {
                    return inst_.points[static_cast<std::size_t>(a)].weight >
                           inst_.points[static_cast<std::size_t>(b)].weight;
                });
                for (auto& pt : inst_.points) pt.priority = false;
                for (int k = 0; k < std::min(top_k_heavy_, n); ++k) {
                    inst_.points[static_cast<std::size_t>(order[static_cast<std::size_t>(k)])].priority = true;
                }
                if (prio_mode_ui_ == 0) prio_mode_ui_ = 1;
                mark_scene_edited();
                status_msg_ = "已将最重 " + std::to_string(std::min(top_k_heavy_, n)) + " 个点标记为优先。";
            }
            ImGui::SameLine();
            if (ImGui::Button("清除手动优先")) {
                for (auto& pt : inst_.points) pt.priority = false;
                mark_scene_edited();
                status_msg_ = "已清除手动优先标记。";
            }

            ImGui::Separator();
            if (ImGui::CollapsingHeader("随机点集生成", ImGuiTreeNodeFlags_DefaultOpen)) {
                ImGui::SliderInt("点数 N", &gen_n_, 3, 500, "%d", ImGuiSliderFlags_AlwaysClamp);
                ImGui::InputFloat("生成 W_base", &gen_w_base_, 1.0f, 5.0f, "%.1f");
                if (!std::isfinite(gen_w_base_)) gen_w_base_ = 0.0f;
                ImGui::InputInt("随机种子", &gen_seed_);
                gen_seed_ = std::max(0, gen_seed_);
                ImGui::SliderFloat("坐标范围 ±", &gen_coord_range_, 5.0f, 100.0f, "%.0f", ImGuiSliderFlags_AlwaysClamp);
                const char* w_dists[] = {"均匀 [1,15]", "偏态 (80%轻+20%重)", "双峰分布"};
                ImGui::Combo("重量分布", &gen_weight_dist_, w_dists, 3);
                const char* s_dists[] = {"均匀随机", "重物靠近原点", "重物远离原点"};
                ImGui::Combo("空间布局", &gen_spatial_dist_, s_dists, 3);
                ImGui::SliderFloat("随机优先比例", &gen_prio_ratio_, 0.0f, 0.8f, "%.2f", ImGuiSliderFlags_AlwaysClamp);
                if (ImGui::Button("生成新点集", {-1.0f, 0.0f})) {
                    generate_random_instance(canvas);
                }
            }

            ImGui::Separator();
            ImGui::TextUnformatted("鼠标加点默认值");
            ImGui::SliderFloat("新点重量 (kg)", &new_point_weight_, 0.0f, 30.0f, "%.1f", ImGuiSliderFlags_AlwaysClamp);
            ImGui::Checkbox("新点设为优先", &new_point_priority_);

            if (selected_idx_ >= 0 && static_cast<std::size_t>(selected_idx_) < inst_.points.size()) {
                ImGui::Separator();
                auto& pt = inst_.points[static_cast<std::size_t>(selected_idx_)];
                ImGui::Text("编辑选中点 #%d", pt.id);
                float fx = static_cast<float>(pt.x);
                float fy = static_cast<float>(pt.y);
                float fw = static_cast<float>(pt.weight);
                bool fp = pt.priority;
                bool changed = false;
                changed |= ImGui::InputFloat("X", &fx, 0.5f, 2.0f, "%.2f");
                changed |= ImGui::InputFloat("Y", &fy, 0.5f, 2.0f, "%.2f");
                changed |= ImGui::InputFloat("重量 (kg)", &fw, 0.5f, 2.0f, "%.2f");
                changed |= ImGui::Checkbox("手动优先点", &fp);
                if (changed && std::isfinite(fx) && std::isfinite(fy) && std::isfinite(fw)) {
                    pt.x = fx;
                    pt.y = fy;
                    pt.weight = std::max(0.0f, fw);
                    pt.priority = fp;
                    mark_scene_edited();
                }
                if (ImGui::Button("删除该点")) {
                    delete_point(selected_idx_);
                }
            }
            ImGui::PopItemWidth();
            ImGui::EndTabItem();
        }

        // -------------------------------------------------------------------
        // Tab 2: 算法与对比
        // -------------------------------------------------------------------
        if (ImGui::BeginTabItem("算法与对比", nullptr, t1_flags)) {
            const std::uint64_t dp_bytes = estimate_bitmask_dp_bytes(n, p_cnt);
            if (dp_bytes > 4ull * 1024ull * 1024ull * 1024ull) {
                ImGui::Text("当前规模: N=%d, P=%d (DP 预估内存: 超出上限)", n, p_cnt);
            } else {
                ImGui::Text("当前规模: N=%d, P=%d (DP 预估内存: %.2f MiB)", n, p_cnt,
                            static_cast<double>(dp_bytes) / (1024.0 * 1024.0));
            }

            for (auto& e : solvers_) {
                ImGui::PushID(e.id.c_str());
                ImGui::ColorButton("##c", ImVec4(e.color), ImGuiColorEditFlags_NoTooltip, {14.0f, 14.0f});
                ImGui::SameLine();
                ImGui::SetCursorPosY(ImGui::GetCursorPosY() - 2.0f);
                ImGui::Checkbox(e.display_name.c_str(), &e.selected);
                ImGui::PopID();
            }

            if (ImGui::CollapsingHeader("元启发式参数 (SA / GA)")) {
                ImGui::TextDisabled("注: GUI 默认采用较快的交互参数，低于 CLI 基准默认值。");
                ImGui::InputInt("SA 总迭代数", &sa_opts_.iterations, 10000);
                sa_opts_.iterations = std::clamp(sa_opts_.iterations, 1, 1000000000);
                const int max_restarts = std::min(8, sa_opts_.iterations);
                sa_opts_.restarts = std::min(sa_opts_.restarts, max_restarts);
                ImGui::SliderInt("SA 重启次数", &sa_opts_.restarts, 1, max_restarts, "%d", ImGuiSliderFlags_AlwaysClamp);
                int sa_seed = static_cast<int>(sa_opts_.seed);
                if (ImGui::InputInt("SA 种子", &sa_seed)) sa_opts_.seed = static_cast<std::uint32_t>(std::max(0, sa_seed));

                ImGui::SliderInt("GA 种群规模", &ga_opts_.population_size, 16, 128, "%d", ImGuiSliderFlags_AlwaysClamp);
                ImGui::SliderInt("GA 迭代代数", &ga_opts_.generations, 10, 300, "%d", ImGuiSliderFlags_AlwaysClamp);
                ImGui::Checkbox("启用 Memetic 局部搜索", &ga_opts_.memetic_local_search);
                if (ga_opts_.memetic_local_search) {
                    ImGui::SliderInt("GA 局部搜索轮数", &ga_opts_.local_search_budget, 0, 50, "%d", ImGuiSliderFlags_AlwaysClamp);
                }
                int ga_seed = static_cast<int>(ga_opts_.seed);
                if (ImGui::InputInt("GA 种子", &ga_seed)) ga_opts_.seed = static_cast<std::uint32_t>(std::max(0, ga_seed));
            }

            if (ImGui::Button("运行所选算法", {-1.0f, 34.0f})) {
                run_selected_solvers();
            }
            if (ImGui::Button("一键对比: 无约束 vs 优先点额外能耗")) {
                run_priority_penalty_compare();
            }
            if (has_penalty_compare_) {
                ImGui::TextWrapped(
                    "[%s] P=%d | 无约束: %.2f | 约束: %.2f | 额外代价: %s",
                    penalty_algo_name_.c_str(),
                    penalty_prio_count_,
                    penalty_free_energy_,
                    penalty_prio_energy_,
                    penalty_pct_.c_str()
                );
            }

            ImGui::Separator();
            if (reference_.energy) {
                ImGui::Text("%s  %.2f", reference_.exact ? "误差基准为精确解" : "差距基准为本次最佳解（未求精确解）",
                            *reference_.energy);
            }
            const auto rows = std::count_if(solvers_.begin(), solvers_.end(), [](const auto& e) { return e.enabled; });
            const float height = (std::min(5, static_cast<int>(rows)) + 1) *
                                 (ImGui::GetFrameHeight() + ImGui::GetStyle().CellPadding.y * 2) + 10.0f;
            if (ImGui::BeginTable("ResultsTbl", 6, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg |
                ImGuiTableFlags_ScrollX | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingFixedFit, {0, height})) {
                ImGui::TableSetupScrollFreeze(0, 1);
                ImGui::TableSetupColumn("主");
                ImGui::TableSetupColumn("叠");
                ImGui::TableSetupColumn("算法");
                ImGui::TableSetupColumn("能耗");
                ImGui::TableSetupColumn(reference_.exact ? "误差%" : "差距%");
                ImGui::TableSetupColumn("ms / rho");
                ImGui::TableHeadersRow();

                for (int i = 0; i < static_cast<int>(solvers_.size()); ++i) {
                    auto& e = solvers_[static_cast<std::size_t>(i)];
                    if (!e.enabled) continue;
                    ImGui::TableNextRow();
                    ImGui::PushID(i);

                    ImGui::TableSetColumnIndex(0);
                    if (ImGui::RadioButton("##prim", primary_result_idx_ == i)) {
                        primary_result_idx_ = i;
                        e.show_overlay = true;
                        anim_progress_ = 0.0;
                    }

                    ImGui::TableSetColumnIndex(1);
                    ImGui::Checkbox("##ov", &e.show_overlay);

                    ImGui::TableSetColumnIndex(2);
                    ImGui::TextColored(ImVec4(e.color), "%s", e.display_name.c_str());
                    if (ImGui::IsItemHovered()) {
                        ImGui::SetTooltip(
                            "探索节点/步数: %llu\n剪枝/接受数: %llu\n类型: %s\n优先约束: %s",
                            static_cast<unsigned long long>(e.result.states_explored),
                            static_cast<unsigned long long>(e.result.states_pruned),
                            e.result.is_exact ? "精确解" : "近似解",
                            e.result.respects_priority ? "满足" : "违背"
                        );
                    }

                    ImGui::TableSetColumnIndex(3);
                    if (e.result.energy >= 100000.0) {
                        ImGui::Text("%.0f", e.result.energy);
                    } else if (e.result.energy >= 10000.0) {
                        ImGui::Text("%.1f", e.result.energy);
                    } else {
                        ImGui::Text("%.2f", e.result.energy);
                    }

                    ImGui::TableSetColumnIndex(4);
                    if (const auto gap = reference_.gap_percent(e.result.energy)) ImGui::Text("%.2f%%", *gap);
                    else ImGui::TextUnformatted("--");

                    ImGui::TableSetColumnIndex(5);
                    ImGui::Text("%.2f / %+.2f", e.result.elapsed_ms, e.spearman_rho);

                    ImGui::PopID();
                }
                ImGui::EndTable();
            }

            // Embedded convergence curve for SA / GA
            bool any_conv = false;
            for (const auto& e : solvers_) {
                if (e.enabled && !e.result.convergence.empty()) {
                    if (!any_conv) {
                        ImGui::Separator();
                        ImGui::TextUnformatted("收敛曲线（最优能耗）");
                        ImGui::SameLine();
                        ImGui::Checkbox("按耗时绘制", &plot_time_);
                        any_conv = true;
                    }
                    draw_convergence(e, plot_time_);
                }
            }
            if (any_conv) {
                ImGui::TextDisabled("导出使用上次求解的参数，修改参数后请重新运行。");
                ImGui::InputText("##conv_csv", convergence_path_buf_, sizeof(convergence_path_buf_));
                if (ImGui::Button("导出收敛日志 CSV")) {
                    try {
                        std::vector<const SolveResult*> curves;
                        for (const auto& e : solvers_) {
                            if (e.enabled && !e.result.convergence.empty()) curves.push_back(&e.result);
                        }
                        export_convergence_csv(convergence_path_buf_, solved_header_, curves);
                        status_msg_ = std::string("收敛日志已导出: ") + convergence_path_buf_;
                    } catch (const std::exception& ex) {
                        status_msg_ = std::string("导出失败: ") + ex.what();
                    }
                }
            }
            ImGui::EndTabItem();
        }

        // -------------------------------------------------------------------
        // Tab 3: 显示与回放
        // -------------------------------------------------------------------
        if (ImGui::BeginTabItem("显示与回放", nullptr, t2_flags)) {
            const char* color_modes[] = {"单色算法配色", "按实时总载重热力着色", "按单段能耗热力着色"};
            int cm = static_cast<int>(render_opts_.edge_color_mode);
            if (ImGui::Combo("边着色模式", &cm, color_modes, 3)) {
                render_opts_.edge_color_mode = static_cast<EdgeColorMode>(cm);
            }
            ImGui::Checkbox("显示坐标网格", &render_opts_.show_grid);
            ImGui::Checkbox("显示节点编号与重量", &render_opts_.show_labels);
            ImGui::Checkbox("显示拾取序号徽章", &render_opts_.show_order_badges);
            ImGui::Checkbox("叠显其他已勾选路径", &render_opts_.show_overlays);
            ImGui::Checkbox("显示返回原点路径", &render_opts_.show_return_edge);

            if (ImGui::Button("自适应居中视图", {-1.0f, 0.0f})) {
                camera_.fit_to_instance(inst_, canvas);
            }

            ImGui::Separator();
            ImGui::TextUnformatted("机器人抓物动画回放");
            const bool has_primary = (primary_result_idx_ >= 0 &&
                solvers_[static_cast<std::size_t>(primary_result_idx_)].enabled &&
                !solvers_[static_cast<std::size_t>(primary_result_idx_)].result.route.empty());
            if (!has_primary) {
                ImGui::TextDisabled("请先在“算法与对比”页运行至少一个算法。");
            } else {
                const auto& pr = solvers_[static_cast<std::size_t>(primary_result_idx_)].result;
                const float max_prog = static_cast<float>(pr.route.size() + 1);
                if (ImGui::Button(anim_playing_ ? "暂停" : "播放")) {
                    anim_visible_ = true;
                    if (!anim_playing_ && anim_progress_ >= max_prog - 1e-4) {
                        anim_progress_ = 0.0;
                    }
                    anim_playing_ = !anim_playing_;
                }
                ImGui::SameLine();
                if (ImGui::Button("重置")) {
                    anim_playing_ = false;
                    anim_visible_ = true;
                    anim_progress_ = 0.0;
                }
                ImGui::SameLine();
                ImGui::Checkbox("显示机器人", &anim_visible_);

                float prog_f = static_cast<float>(anim_progress_);
                if (ImGui::SliderFloat("回放进度", &prog_f, 0.0f, max_prog, "%.2f 段")) {
                    anim_visible_ = true;
                    anim_progress_ = static_cast<double>(prog_f);
                }
                ImGui::SliderFloat("播放速度", &anim_speed_, 0.25f, 8.0f, "%.2f 段/秒");
                ImGui::Text("当前算法: %s", solvers_[static_cast<std::size_t>(primary_result_idx_)].display_name.c_str());
                ImGui::Text("总能耗: %.4f kg*m", pr.energy);
            }

            ImGui::Separator();
            ImGui::Text("帧率: %.1f FPS", ImGui::GetIO().Framerate);
            ImGui::TextWrapped("提示: 空格+左键拖动 或 鼠标中键拖动 可平移画布；滚轮围绕光标缩放。");
            ImGui::EndTabItem();
        }

        ImGui::EndTabBar();
    }

    ImGui::End();
}

} // namespace robot::gui
