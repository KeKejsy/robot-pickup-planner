#pragma once

#include "core/metaheuristic.hpp"
#include "core/problem.hpp"
#include "core/solver_types.hpp"
#include "gui/renderer.hpp"

#include <SFML/Graphics.hpp>

#include <string>
#include <vector>

namespace robot::gui {

struct SolverEntry {
    std::string id;
    std::string display_name;
    bool selected = false;
    bool enabled = false;
    bool show_overlay = false;
    SolveResult result;
    double spearman_rho = 0.0;
    sf::Color color;
};

class RobotGuiApp {
public:
    RobotGuiApp();

    bool load_initial_file(const std::string& path);
    void run_default_demo_solve();
    void handle_event(const sf::Event& event, const sf::FloatRect& canvas);
    void update(float dt, const sf::FloatRect& canvas);
    void render(sf::RenderWindow& window, const sf::FloatRect& canvas, const sf::Font* font);
    void draw_side_panel(const sf::FloatRect& panel_rect, const sf::FloatRect& canvas);

    void set_active_tab(int tab_idx) noexcept { pending_tab_ = tab_idx; }
    void set_anim_preview(double progress) noexcept {
        anim_visible_ = true;
        anim_playing_ = false;
        anim_progress_ = progress;
    }
    static void apply_theme();

private:
    void init_solver_entries();
    void scan_csv_presets();
    void clear_results();
    void mark_scene_edited();
    void run_selected_solvers();
    void run_priority_penalty_compare();
    void generate_random_instance(const sf::FloatRect& canvas);
    void add_point_at(double wx, double wy);
    void delete_point(int idx);
    int hit_test_point(float sx, float sy, const sf::FloatRect& canvas) const;
    SolveOptions current_solve_options() const noexcept;
    std::vector<bool> current_priority_flags() const;
    std::vector<OverlayRoute> build_overlay_routes() const;
    int next_point_id() const noexcept;

    ProblemInstance inst_;
    CameraState camera_;
    CanvasRenderer renderer_;
    RenderOptions render_opts_;

    // Interaction state
    bool needs_fit_ = true;
    int selected_idx_ = -1;
    int hovered_idx_ = -1;
    int dragging_idx_ = -1;
    bool panning_ = false;
    sf::Vector2f last_mouse_pos_{0.0f, 0.0f};
    sf::Vector2f press_mouse_pos_{0.0f, 0.0f};
    bool moved_while_drag_ = false;

    // File & preset controls
    char csv_path_buf_[1024] = "data/small_n10/sample_demo.csv";
    char convergence_path_buf_[260] = "results/gui_convergence.csv";
    std::vector<std::string> csv_presets_;
    int selected_preset_idx_ = -1;
    std::string status_msg_ = "就绪";

    // New point defaults
    float new_point_weight_ = 5.0f;
    bool new_point_priority_ = false;

    // Random generator parameters
    int gen_n_ = 16;
    float gen_w_base_ = 15.0f;
    int gen_seed_ = 42;
    float gen_coord_range_ = 15.0f;
    int gen_weight_dist_ = 0;   // 0=均匀, 1=偏态(80%轻+20%重), 2=双峰
    int gen_spatial_dist_ = 0;  // 0=均匀, 1=重物靠原点, 2=重物远离原点
    float gen_prio_ratio_ = 0.2f;

    // Priority mode controls
    int prio_mode_ui_ = 0;      // 0=无约束, 1=手动标记, 2=重量阈值, 3=手动+阈值
    float weight_threshold_ = 7.0f;
    int top_k_heavy_ = 3;

    // Metaheuristic parameters
    SAOptions sa_opts_;
    GAOptions ga_opts_;

    // Solver list & results
    std::string scene_source_ = "<unsaved>";
    std::string solved_header_;
    std::vector<SolverEntry> solvers_;
    int primary_result_idx_ = -1;
    EnergyReference reference_;
    bool plot_time_ = false;

    // Free vs Priority quick comparison summary
    bool has_penalty_compare_ = false;
    std::string penalty_algo_name_;
    double penalty_free_energy_ = 0.0;
    double penalty_prio_energy_ = 0.0;
    std::string penalty_pct_;
    int penalty_prio_count_ = 0;

    // Animation state
    bool anim_playing_ = false;
    bool anim_visible_ = false;
    float anim_speed_ = 1.6f; // edges per second
    double anim_progress_ = 0.0;
    int pending_tab_ = -1;
};

} // namespace robot::gui
