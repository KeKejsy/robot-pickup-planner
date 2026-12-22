#include "gui/renderer.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>

namespace robot::gui {
namespace {

sf::Color lerp_color(const sf::Color& a, const sf::Color& b, double t) noexcept {
    t = std::clamp(t, 0.0, 1.0);
    return sf::Color(
        static_cast<std::uint8_t>(std::lround(a.r + (b.r - a.r) * t)),
        static_cast<std::uint8_t>(std::lround(a.g + (b.g - a.g) * t)),
        static_cast<std::uint8_t>(std::lround(a.b + (b.b - a.b) * t)),
        static_cast<std::uint8_t>(std::lround(a.a + (b.a - a.a) * t))
    );
}

sf::Color heatmap_color(double t) noexcept {
    t = std::clamp(t, 0.0, 1.0);
    const sf::Color cool(66, 178, 255);
    const sf::Color mid(250, 204, 72);
    const sf::Color hot(242, 78, 78);
    return (t < 0.5) ? lerp_color(cool, mid, t * 2.0) : lerp_color(mid, hot, (t - 0.5) * 2.0);
}

double nice_grid_step(double pixels_per_unit) noexcept {
    const double target_px = 68.0;
    const double raw = target_px / std::max(1e-6, pixels_per_unit);
    const double mag = std::pow(10.0, std::floor(std::log10(raw)));
    const double norm = raw / mag;
    if (norm <= 1.5) return 1.0 * mag;
    if (norm <= 3.5) return 2.0 * mag;
    if (norm <= 7.5) return 5.0 * mag;
    return 10.0 * mag;
}

void draw_thick_segment(
    sf::VertexArray& tris,
    sf::Vector2f p0,
    sf::Vector2f p1,
    float thickness,
    sf::Color c0,
    sf::Color c1
) {
    const sf::Vector2f d = p1 - p0;
    const float len = std::hypot(d.x, d.y);
    if (len < 1e-4f) {
        return;
    }
    const sf::Vector2f n(-d.y / len * (thickness * 0.5f), d.x / len * (thickness * 0.5f));
    const sf::Vector2f a = p0 + n;
    const sf::Vector2f b = p0 - n;
    const sf::Vector2f c = p1 - n;
    const sf::Vector2f e = p1 + n;
    tris.append({a, c0});
    tris.append({b, c0});
    tris.append({c, c1});
    tris.append({a, c0});
    tris.append({c, c1});
    tris.append({e, c1});
}

void draw_dashed_segment(
    sf::VertexArray& tris,
    sf::Vector2f p0,
    sf::Vector2f p1,
    float thickness,
    float dash_len,
    float gap_len,
    sf::Color color
) {
    const sf::Vector2f d = p1 - p0;
    const float len = std::hypot(d.x, d.y);
    if (len < 1e-3f) {
        return;
    }
    const sf::Vector2f dir = d / len;
    const float period = dash_len + gap_len;
    for (float s = 0.0f; s < len; s += period) {
        const float e = std::min(len, s + dash_len);
        draw_thick_segment(tris, p0 + dir * s, p0 + dir * e, thickness, color, color);
    }
}

void draw_arrow_head(
    sf::VertexArray& tris,
    sf::Vector2f p0,
    sf::Vector2f p1,
    float size,
    sf::Color color
) {
    const sf::Vector2f d = p1 - p0;
    const float len = std::hypot(d.x, d.y);
    if (len < size * 2.2f) {
        return;
    }
    const sf::Vector2f dir = d / len;
    const sf::Vector2f perp(-dir.y, dir.x);
    // Place arrow head slightly past the midpoint for crisp visual flow.
    const sf::Vector2f tip = p0 + dir * (len * 0.58f);
    const sf::Vector2f base = tip - dir * size;
    tris.append({tip, color});
    tris.append({base + perp * (size * 0.52f), color});
    tris.append({base - perp * (size * 0.52f), color});
}

std::string format_tick(double val) {
    if (std::abs(val) < 1e-9) return "0";
    std::ostringstream oss;
    if (std::abs(val - std::round(val)) < 1e-6) {
        oss << static_cast<long long>(std::llround(val));
    } else {
        oss << std::fixed << std::setprecision(1) << val;
    }
    return oss.str();
}

} // namespace

sf::String utf8_to_sf(const std::string& text) {
    return sf::String::fromUtf8(text.begin(), text.end());
}

sf::Vector2f CameraState::world_to_screen(double wx, double wy, const sf::FloatRect& canvas) const noexcept {
    const float cx = canvas.position.x + canvas.size.x * 0.5f;
    const float cy = canvas.position.y + canvas.size.y * 0.5f;
    return {
        cx + static_cast<float>((wx - center_x) * pixels_per_unit),
        cy - static_cast<float>((wy - center_y) * pixels_per_unit),
    };
}

sf::Vector2<double> CameraState::screen_to_world(float sx, float sy, const sf::FloatRect& canvas) const noexcept {
    const float cx = canvas.position.x + canvas.size.x * 0.5f;
    const float cy = canvas.position.y + canvas.size.y * 0.5f;
    return {
        center_x + static_cast<double>(sx - cx) / pixels_per_unit,
        center_y - static_cast<double>(sy - cy) / pixels_per_unit,
    };
}

void CameraState::fit_to_instance(const ProblemInstance& inst, const sf::FloatRect& canvas) {
    double min_x = 0.0, max_x = 0.0;
    double min_y = 0.0, max_y = 0.0;
    for (const auto& p : inst.points) {
        min_x = std::min(min_x, p.x);
        max_x = std::max(max_x, p.x);
        min_y = std::min(min_y, p.y);
        max_y = std::max(max_y, p.y);
    }
    if (inst.points.empty()) {
        min_x = -8.0;
        max_x = 8.0;
        min_y = -6.0;
        max_y = 6.0;
    }
    center_x = (min_x + max_x) * 0.5;
    center_y = (min_y + max_y) * 0.5;
    const double span_x = std::max(4.0, (max_x - min_x) * 1.28);
    const double span_y = std::max(4.0, (max_y - min_y) * 1.28);
    const double ppu_x = canvas.size.x / span_x;
    const double ppu_y = canvas.size.y / span_y;
    pixels_per_unit = std::clamp(std::min(ppu_x, ppu_y), 2.5, 160.0);
}

sf::Vector2f CanvasRenderer::compute_anim_position(
    const ProblemInstance& inst,
    const std::vector<int>& route,
    double edge_progress,
    const CameraState& camera,
    const sf::FloatRect& canvas,
    int& out_picked_count,
    double& out_current_load,
    double& out_current_energy
) {
    const std::size_t n = route.size();
    if (n == 0) {
        out_picked_count = 0;
        out_current_load = inst.w_base;
        out_current_energy = 0.0;
        return camera.world_to_screen(0.0, 0.0, canvas);
    }

    const double max_prog = static_cast<double>(n + 1);
    const double clamped = std::clamp(edge_progress, 0.0, max_prog);
    std::size_t seg = static_cast<std::size_t>(std::floor(clamped));
    double frac = clamped - static_cast<double>(seg);
    if (seg >= n + 1) {
        seg = n;
        frac = 1.0;
    }

    auto vertex_xy = [&](std::size_t k) -> std::pair<double, double> {
        if (k == 0 || k == n + 1) return {0.0, 0.0};
        const auto& p = inst.points[static_cast<std::size_t>(route[k - 1])];
        return {p.x, p.y};
    };

    double load = inst.w_base;
    double energy = 0.0;
    for (std::size_t k = 0; k < seg; ++k) {
        const auto [ax, ay] = vertex_xy(k);
        const auto [bx, by] = vertex_xy(k + 1);
        energy += distance(ax, ay, bx, by) * load;
        if (k + 1 <= n) {
            load += inst.points[static_cast<std::size_t>(route[k])].weight;
        }
    }

    const auto [ax, ay] = vertex_xy(seg);
    const auto [bx, by] = vertex_xy(seg + 1);
    const double cur_x = ax + (bx - ax) * frac;
    const double cur_y = ay + (by - ay) * frac;
    energy += distance(ax, ay, cur_x, cur_y) * load;

    out_picked_count = static_cast<int>(std::min<std::size_t>(seg, n));
    out_current_load = load;
    out_current_energy = energy;
    return camera.world_to_screen(cur_x, cur_y, canvas);
}

void CanvasRenderer::render(
    sf::RenderWindow& window,
    const sf::FloatRect& canvas,
    const CameraState& camera,
    const ProblemInstance& inst,
    const std::vector<bool>& priority_flags,
    const std::vector<OverlayRoute>& routes,
    const RenderOptions& opts,
    const sf::Font* font
) const {
    // Background panel
    sf::RectangleShape bg(canvas.size);
    bg.setPosition(canvas.position);
    bg.setFillColor(sf::Color(19, 23, 30));
    window.draw(bg);

    // Clip canvas drawing cleanly via viewport-matching view.
    const sf::View prev_view = window.getView();
    const sf::Vector2u win_size = window.getSize();
    if (win_size.x == 0 || win_size.y == 0) {
        return;
    }
    sf::View canvas_view(canvas);
    canvas_view.setViewport(sf::FloatRect(
        {canvas.position.x / static_cast<float>(win_size.x),
         canvas.position.y / static_cast<float>(win_size.y)},
        {canvas.size.x / static_cast<float>(win_size.x),
         canvas.size.y / static_cast<float>(win_size.y)}
    ));
    window.setView(canvas_view);

    const double left_w = camera.screen_to_world(canvas.position.x, canvas.position.y, canvas).x;
    const double right_w = camera.screen_to_world(canvas.position.x + canvas.size.x, canvas.position.y, canvas).x;
    const double top_w = camera.screen_to_world(canvas.position.x, canvas.position.y, canvas).y;
    const double bot_w = camera.screen_to_world(canvas.position.x, canvas.position.y + canvas.size.y, canvas).y;

    // 1. Adaptive grid & coordinate axes
    if (opts.show_grid) {
        const double step = nice_grid_step(camera.pixels_per_unit);
        sf::VertexArray grid_lines(sf::PrimitiveType::Lines);
        const sf::Color grid_col(35, 41, 52);
        const sf::Color axis_col(84, 98, 122);

        const double start_x = std::floor(left_w / step) * step;
        for (double wx = start_x; wx <= right_w + step * 0.5; wx += step) {
            const bool is_axis = std::abs(wx) < step * 1e-6;
            const sf::Vector2f p = camera.world_to_screen(wx, 0.0, canvas);
            grid_lines.append({{p.x, canvas.position.y}, is_axis ? axis_col : grid_col});
            grid_lines.append({{p.x, canvas.position.y + canvas.size.y}, is_axis ? axis_col : grid_col});
        }
        const double start_y = std::floor(bot_w / step) * step;
        for (double wy = start_y; wy <= top_w + step * 0.5; wy += step) {
            const bool is_axis = std::abs(wy) < step * 1e-6;
            const sf::Vector2f p = camera.world_to_screen(0.0, wy, canvas);
            grid_lines.append({{canvas.position.x, p.y}, is_axis ? axis_col : grid_col});
            grid_lines.append({{canvas.position.x + canvas.size.x, p.y}, is_axis ? axis_col : grid_col});
        }
        window.draw(grid_lines);

        if (font != nullptr) {
            const sf::Vector2f origin_px = camera.world_to_screen(0.0, 0.0, canvas);
            const float tick_y = std::clamp(origin_px.y + 4.0f, canvas.position.y + 4.0f, canvas.position.y + canvas.size.y - 18.0f);
            for (double wx = start_x; wx <= right_w + step * 0.5; wx += step) {
                if (std::abs(wx) < step * 1e-6) continue;
                const sf::Vector2f p = camera.world_to_screen(wx, 0.0, canvas);
                sf::Text t(*font, format_tick(wx), 11);
                t.setFillColor(sf::Color(115, 128, 150));
                t.setPosition({p.x + 3.0f, tick_y});
                window.draw(t);
            }
            const float tick_x = std::clamp(origin_px.x + 5.0f, canvas.position.x + 4.0f, canvas.position.x + canvas.size.x - 36.0f);
            for (double wy = start_y; wy <= top_w + step * 0.5; wy += step) {
                if (std::abs(wy) < step * 1e-6) continue;
                const sf::Vector2f p = camera.world_to_screen(0.0, wy, canvas);
                sf::Text t(*font, format_tick(wy), 11);
                t.setFillColor(sf::Color(115, 128, 150));
                t.setPosition({tick_x, p.y + 2.0f});
                window.draw(t);
            }
        }
    }

    // 2. Overlay secondary routes first (dashed thinner lines)
    sf::VertexArray route_tris(sf::PrimitiveType::Triangles);
    if (opts.show_overlays) {
        for (const auto& ov : routes) {
            if (ov.is_primary || ov.result == nullptr || ov.result->route.empty()) {
                continue;
            }
            const auto& r = ov.result->route;
            sf::Color col = ov.color;
            col.a = 175;
            sf::Vector2f prev = camera.world_to_screen(0.0, 0.0, canvas);
            for (int idx : r) {
                const auto& p = inst.points[static_cast<std::size_t>(idx)];
                const sf::Vector2f cur = camera.world_to_screen(p.x, p.y, canvas);
                draw_dashed_segment(route_tris, prev, cur, 2.0f, 8.0f, 6.0f, col);
                prev = cur;
            }
            if (opts.show_return_edge) {
                draw_dashed_segment(route_tris, prev, camera.world_to_screen(0.0, 0.0, canvas), 2.0f, 8.0f, 6.0f, col);
            }
        }
    }

    // 3. Draw primary route on top with directional arrowheads & optional heatmap
    const OverlayRoute* primary = nullptr;
    for (const auto& ov : routes) {
        if (ov.is_primary && ov.result != nullptr && !ov.result->route.empty()) {
            primary = &ov;
            break;
        }
    }

    const std::size_t n = inst.points.size();
    std::vector<int> visit_order(n, -1);

    if (primary != nullptr) {
        const auto& r = primary->result->route;
        const std::size_t rn = r.size();
        for (std::size_t k = 0; k < rn; ++k) {
            visit_order[static_cast<std::size_t>(r[k])] = static_cast<int>(k + 1);
        }

        double total_w = 0.0;
        for (const auto& p : inst.points) total_w += p.weight;
        const double max_load = inst.w_base + total_w;

        std::vector<double> edge_loads(rn + 1, inst.w_base);
        std::vector<double> edge_energies(rn + 1, 0.0);
        double cur_load = inst.w_base;
        double max_edge_e = 1e-9;
        double px = 0.0, py = 0.0;
        for (std::size_t k = 0; k <= rn; ++k) {
            double nx = 0.0, ny = 0.0;
            if (k < rn) {
                const auto& p = inst.points[static_cast<std::size_t>(r[k])];
                nx = p.x;
                ny = p.y;
            }
            edge_loads[k] = cur_load;
            edge_energies[k] = distance(px, py, nx, ny) * cur_load;
            max_edge_e = std::max(max_edge_e, edge_energies[k]);
            if (k < rn) {
                cur_load += inst.points[static_cast<std::size_t>(r[k])].weight;
            }
            px = nx;
            py = ny;
        }

        const float thickness = (rn <= 40) ? 3.2f : (rn <= 150 ? 2.2f : 1.5f);
        const float arrow_sz = (rn <= 40) ? 10.0f : (rn <= 120 ? 7.0f : 0.0f);

        sf::Vector2f prev = camera.world_to_screen(0.0, 0.0, canvas);
        for (std::size_t k = 0; k <= rn; ++k) {
            if (k == rn && !opts.show_return_edge) {
                break;
            }
            const sf::Vector2f cur = (k < rn)
                ? camera.world_to_screen(inst.points[static_cast<std::size_t>(r[k])].x,
                                         inst.points[static_cast<std::size_t>(r[k])].y,
                                         canvas)
                : camera.world_to_screen(0.0, 0.0, canvas);

            sf::Color col = primary->color;
            if (opts.edge_color_mode == EdgeColorMode::LoadHeatmap) {
                const double t = (max_load > inst.w_base + 1e-9)
                    ? (edge_loads[k] - inst.w_base) / (max_load - inst.w_base)
                    : 0.0;
                col = heatmap_color(t);
            } else if (opts.edge_color_mode == EdgeColorMode::EdgeEnergyHeatmap) {
                col = heatmap_color(edge_energies[k] / max_edge_e);
            }

            if (k == rn) {
                // Slightly distinguish return-to-origin leg while preserving color encoding.
                draw_thick_segment(route_tris, prev, cur, thickness + 0.4f, col, col);
            } else {
                draw_thick_segment(route_tris, prev, cur, thickness, col, col);
            }
            if (arrow_sz > 0.0f) {
                draw_arrow_head(route_tris, prev, cur, arrow_sz, sf::Color(255, 255, 255, 215));
            }
            prev = cur;
        }
    }
    window.draw(route_tris);

    // 4. Origin marker O(0, 0)
    const sf::Vector2f origin_pos = camera.world_to_screen(0.0, 0.0, canvas);
    sf::RectangleShape origin_outer({16.0f, 16.0f});
    origin_outer.setOrigin({8.0f, 8.0f});
    origin_outer.setPosition(origin_pos);
    origin_outer.setRotation(sf::degrees(45.0f));
    origin_outer.setFillColor(sf::Color(52, 211, 153));
    origin_outer.setOutlineThickness(2.0f);
    origin_outer.setOutlineColor(sf::Color(236, 253, 245));
    window.draw(origin_outer);

    if (font != nullptr) {
        sf::Text o_txt(*font, utf8_to_sf("O(0,0) 起点/终点"), 12);
        o_txt.setFillColor(sf::Color(110, 231, 183));
        o_txt.setPosition({origin_pos.x - 46.0f, origin_pos.y + 16.0f});
        const auto ob = o_txt.getGlobalBounds();
        sf::RectangleShape opill({ob.size.x + 6.0f, ob.size.y + 4.0f});
        opill.setPosition({ob.position.x - 3.0f, ob.position.y - 2.0f});
        opill.setFillColor(sf::Color(15, 20, 28, 205));
        window.draw(opill);
        window.draw(o_txt);
    }

    // 5. Item points
    double max_w = 1e-9;
    for (const auto& p : inst.points) max_w = std::max(max_w, p.weight);

    const float base_min_r = (n <= 40) ? 7.0f : (n <= 150 ? 4.5f : 3.2f);
    const float base_max_r = (n <= 40) ? 16.0f : (n <= 150 ? 10.0f : 7.0f);

    for (std::size_t i = 0; i < n; ++i) {
        const auto& p = inst.points[i];
        const sf::Vector2f pos = camera.world_to_screen(p.x, p.y, canvas);
        const double w_norm = (max_w > 1e-9) ? (p.weight / max_w) : 0.0;
        const float r = base_min_r + static_cast<float>(w_norm) * (base_max_r - base_min_r);
        const bool is_prio = (i < priority_flags.size()) && priority_flags[i];
        const bool is_sel = (static_cast<int>(i) == opts.selected_index);
        const bool is_hov = (static_cast<int>(i) == opts.hovered_index);
        const bool is_picked = opts.anim_active && visit_order[i] > 0 && visit_order[i] <= opts.anim_picked_count;

        if (is_sel || is_hov) {
            sf::CircleShape halo(r + 6.5f);
            halo.setOrigin({r + 6.5f, r + 6.5f});
            halo.setPosition(pos);
            halo.setFillColor(sf::Color(255, 255, 255, is_sel ? 55 : 35));
            halo.setOutlineThickness(2.0f);
            halo.setOutlineColor(is_sel ? sf::Color(125, 211, 252) : sf::Color(226, 232, 240));
            window.draw(halo);
        }

        if (is_prio) {
            sf::CircleShape ring(r + 3.8f);
            ring.setOrigin({r + 3.8f, r + 3.8f});
            ring.setPosition(pos);
            ring.setFillColor(sf::Color::Transparent);
            ring.setOutlineThickness(2.2f);
            ring.setOutlineColor(sf::Color(251, 191, 36));
            window.draw(ring);
        }

        sf::Color fill = lerp_color(sf::Color(70, 160, 245), sf::Color(240, 95, 85), w_norm);
        if (is_picked) {
            fill = sf::Color(52, 211, 153);
        }

        sf::CircleShape dot(r);
        dot.setOrigin({r, r});
        dot.setPosition(pos);
        dot.setFillColor(fill);
        dot.setOutlineThickness(1.4f);
        dot.setOutlineColor(sf::Color(15, 23, 42));
        window.draw(dot);

        // Pickup order number inside/centered on the dot
        if (font != nullptr && opts.show_order_badges && visit_order[i] > 0 && n <= 80) {
            const std::string ord_s = std::to_string(visit_order[i]);
            sf::Text ord(*font, ord_s, (r >= 10.0f) ? 12u : 10u);
            ord.setFillColor(sf::Color(10, 15, 25));
            const auto bounds = ord.getLocalBounds();
            ord.setPosition({
                pos.x - bounds.size.x * 0.5f - bounds.position.x,
                pos.y - bounds.size.y * 0.5f - bounds.position.y,
            });
            window.draw(ord);
        }
    }

    // 5b. Draw node labels in a separate pass above all circles
    if (font != nullptr && opts.show_labels) {
        for (std::size_t i = 0; i < n; ++i) {
            const bool is_sel = (static_cast<int>(i) == opts.selected_index);
            const bool is_hov = (static_cast<int>(i) == opts.hovered_index);
            if (!(n <= 40 || is_hov || is_sel)) {
                continue;
            }
            const auto& p = inst.points[i];
            const sf::Vector2f pos = camera.world_to_screen(p.x, p.y, canvas);
            const double w_norm = (max_w > 1e-9) ? (p.weight / max_w) : 0.0;
            const float r = base_min_r + static_cast<float>(w_norm) * (base_max_r - base_min_r);
            const bool is_prio = (i < priority_flags.size()) && priority_flags[i];

            std::ostringstream oss;
            oss << '#' << p.id << " (" << std::fixed << std::setprecision(1) << p.weight << "kg)";
            if (is_prio) oss << " *";
            sf::Text lbl(*font, oss.str(), 12);
            lbl.setFillColor(is_prio ? sf::Color(253, 224, 71) : sf::Color(232, 238, 248));
            lbl.setPosition({pos.x + r + 6.0f, pos.y - 8.0f});
            const auto b = lbl.getGlobalBounds();
            sf::RectangleShape pill({b.size.x + 6.0f, b.size.y + 4.0f});
            pill.setPosition({b.position.x - 3.0f, b.position.y - 2.0f});
            pill.setFillColor(sf::Color(15, 20, 28, 200));
            window.draw(pill);
            window.draw(lbl);
        }
    }

    // 6. Animated robot marker
    if (opts.anim_active && primary != nullptr) {
        int picked = 0;
        double load = inst.w_base;
        double energy = 0.0;
        const sf::Vector2f rpos = compute_anim_position(
            inst, primary->result->route, opts.anim_edge_progress, camera, canvas, picked, load, energy
        );
        double total_w = 0.0;
        for (const auto& p : inst.points) total_w += p.weight;
        const double load_ratio = (total_w > 1e-9) ? ((load - inst.w_base) / total_w) : 0.0;

        const float outer_r = 12.0f + static_cast<float>(load_ratio) * 14.0f;
        sf::CircleShape glow(outer_r);
        glow.setOrigin({outer_r, outer_r});
        glow.setPosition(rpos);
        sf::Color gcol = heatmap_color(load_ratio);
        gcol.a = 95;
        glow.setFillColor(gcol);
        glow.setOutlineThickness(2.0f);
        glow.setOutlineColor(sf::Color(255, 255, 255, 230));
        window.draw(glow);

        sf::CircleShape core(6.5f);
        core.setOrigin({6.5f, 6.5f});
        core.setPosition(rpos);
        core.setFillColor(sf::Color(255, 255, 255));
        window.draw(core);

        // Live telemetry badge at top-left of canvas
        if (font != nullptr) {
            sf::RectangleShape hud({295.0f, 84.0f});
            hud.setPosition({canvas.position.x + 14.0f, canvas.position.y + 14.0f});
            hud.setFillColor(sf::Color(15, 20, 28, 220));
            hud.setOutlineThickness(1.0f);
            hud.setOutlineColor(sf::Color(71, 85, 105));
            window.draw(hud);

            std::ostringstream oss;
            const double pct = (opts.anim_total_energy > 1e-9)
                ? (energy / opts.anim_total_energy * 100.0)
                : 0.0;
            oss << "动画回放: 已拾取 " << picked << " / " << n << " 点\n"
                << "当前总载重: " << std::fixed << std::setprecision(2) << load << " kg\n"
                << "累计能耗: " << energy << " kg*m (" << std::setprecision(1) << pct << "%)";
            sf::Text htxt(*font, utf8_to_sf(oss.str()), 13);
            htxt.setFillColor(sf::Color(226, 232, 240));
            htxt.setPosition({canvas.position.x + 26.0f, canvas.position.y + 22.0f});
            window.draw(htxt);
        }
    }

    // 6.5 Heatmap color bar at top-right of canvas when heatmap coloring is active
    if (font != nullptr && opts.edge_color_mode != EdgeColorMode::AlgorithmColor) {
        const float bar_w = 156.0f;
        const float bar_h = 10.0f;
        const float bx = canvas.position.x + canvas.size.x - bar_w - 22.0f;
        const float by = canvas.position.y + 16.0f;
        sf::RectangleShape card({bar_w + 18.0f, 44.0f});
        card.setPosition({bx - 9.0f, by - 6.0f});
        card.setFillColor(sf::Color(15, 20, 28, 210));
        card.setOutlineThickness(1.0f);
        card.setOutlineColor(sf::Color(55, 65, 81));
        window.draw(card);

        const std::string title = (opts.edge_color_mode == EdgeColorMode::LoadHeatmap)
            ? "边着色: 实时总载重 (低 → 高)"
            : "边着色: 单段能耗 (低 → 高)";
        sf::Text ctitle(*font, utf8_to_sf(title), 11);
        ctitle.setFillColor(sf::Color(203, 213, 225));
        ctitle.setPosition({bx, by - 2.0f});
        window.draw(ctitle);

        sf::VertexArray bar(sf::PrimitiveType::Triangles);
        const float gy = by + 18.0f;
        const sf::Color c0 = heatmap_color(0.0);
        const sf::Color c1 = heatmap_color(0.5);
        const sf::Color c2 = heatmap_color(1.0);
        // Left half: cool -> mid
        bar.append({{bx, gy}, c0});
        bar.append({{bx + bar_w * 0.5f, gy}, c1});
        bar.append({{bx + bar_w * 0.5f, gy + bar_h}, c1});
        bar.append({{bx, gy}, c0});
        bar.append({{bx + bar_w * 0.5f, gy + bar_h}, c1});
        bar.append({{bx, gy + bar_h}, c0});
        // Right half: mid -> hot
        bar.append({{bx + bar_w * 0.5f, gy}, c1});
        bar.append({{bx + bar_w, gy}, c2});
        bar.append({{bx + bar_w, gy + bar_h}, c2});
        bar.append({{bx + bar_w * 0.5f, gy}, c1});
        bar.append({{bx + bar_w, gy + bar_h}, c2});
        bar.append({{bx + bar_w * 0.5f, gy + bar_h}, c1});
        window.draw(bar);
    }

    // 7. Compact legend at bottom-left of canvas
    if (font != nullptr) {
        sf::RectangleShape leg({355.0f, 28.0f});
        leg.setPosition({canvas.position.x + 14.0f, canvas.position.y + canvas.size.y - 40.0f});
        leg.setFillColor(sf::Color(15, 20, 28, 205));
        leg.setOutlineThickness(1.0f);
        leg.setOutlineColor(sf::Color(55, 65, 81));
        window.draw(leg);

        sf::Text ltxt(
            *font,
            utf8_to_sf("左键: 加点/拖动  右键: 切换优先  Shift+右键: 删除  滚轮: 缩放"),
            12
        );
        ltxt.setFillColor(sf::Color(180, 192, 210));
        ltxt.setPosition({canvas.position.x + 24.0f, canvas.position.y + canvas.size.y - 34.0f});
        window.draw(ltxt);
    }

    window.setView(prev_view);
}

} // namespace robot::gui
