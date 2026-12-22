#pragma once

#include "core/problem.hpp"
#include "core/solver_types.hpp"

#include <SFML/Graphics.hpp>

#include <cstddef>
#include <vector>

namespace robot::gui {

enum class EdgeColorMode {
    AlgorithmColor = 0,
    LoadHeatmap = 1,
    EdgeEnergyHeatmap = 2,
};

struct OverlayRoute {
    const SolveResult* result = nullptr;
    sf::Color color;
    bool is_primary = false;
};

struct CameraState {
    double center_x = 0.0;
    double center_y = 0.0;
    double pixels_per_unit = 36.0;

    sf::Vector2f world_to_screen(double wx, double wy, const sf::FloatRect& canvas) const noexcept;
    sf::Vector2<double> screen_to_world(float sx, float sy, const sf::FloatRect& canvas) const noexcept;
    void fit_to_instance(const ProblemInstance& inst, const sf::FloatRect& canvas);
};

struct RenderOptions {
    EdgeColorMode edge_color_mode = EdgeColorMode::LoadHeatmap;
    bool show_grid = true;
    bool show_labels = true;
    bool show_order_badges = true;
    bool show_overlays = true;
    bool show_return_edge = true;
    int hovered_index = -1;
    int selected_index = -1;
    // Animation state (when anim_active is true, draws moving robot along primary route)
    bool anim_active = false;
    double anim_edge_progress = 0.0; // [0, N+1], integer k means at vertex v[k]
    int anim_picked_count = 0;
    double anim_current_load = 0.0;
    double anim_current_energy = 0.0;
    double anim_total_energy = 0.0;
};

class CanvasRenderer {
public:
    void render(
        sf::RenderWindow& window,
        const sf::FloatRect& canvas,
        const CameraState& camera,
        const ProblemInstance& inst,
        const std::vector<bool>& priority_flags,
        const std::vector<OverlayRoute>& routes,
        const RenderOptions& opts,
        const sf::Font* font
    ) const;

    static sf::Vector2f compute_anim_position(
        const ProblemInstance& inst,
        const std::vector<int>& route,
        double edge_progress,
        const CameraState& camera,
        const sf::FloatRect& canvas,
        int& out_picked_count,
        double& out_current_load,
        double& out_current_energy
    );
};

sf::String utf8_to_sf(const std::string& text);

} // namespace robot::gui
