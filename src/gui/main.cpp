#include "gui/app.hpp"
#include "core/input.hpp"
#include "core/resources.hpp"
#include "gui/renderer.hpp"

#include <SFML/Graphics.hpp>
#include <imgui-SFML.h>
#include <imgui.h>

#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <optional>
#include <string>
#include <vector>

namespace {

std::optional<std::filesystem::path> find_cjk_font() {
    const auto assets_dir = robot::resource_root() / "assets";
    if (std::filesystem::exists(assets_dir) && std::filesystem::is_directory(assets_dir)) {
        for (const auto& entry : std::filesystem::directory_iterator(assets_dir)) {
            if (!entry.is_regular_file()) continue;
            const auto ext = entry.path().extension().string();
            if (ext == ".ttf" || ext == ".ttc" || ext == ".otf" ||
                ext == ".TTF" || ext == ".TTC" || ext == ".OTF") {
                return entry.path();
            }
        }
    }

    const std::vector<std::filesystem::path> fallbacks = {
        R"(C:\Windows\Fonts\msyh.ttc)",
        R"(C:\Windows\Fonts\simhei.ttf)",
        R"(C:\Windows\Fonts\simsun.ttc)",
    };
    for (const auto& p : fallbacks) {
        if (std::filesystem::exists(p)) {
            return p;
        }
    }
    return std::nullopt;
}

} // namespace

int main(int argc, char* argv[]) try {
    int smoke_frames = 0;
    bool auto_solve = false;
    int initial_tab = -1;
    double initial_anim = -1.0;
    std::string input_path;
    std::string screenshot_path;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--smoke-frames" && i + 1 < argc) {
            smoke_frames = robot::parse_number<int>(argv[++i], arg, 1);
        } else if ((arg == "--input" || arg == "-i") && i + 1 < argc) {
            input_path = argv[++i];
            if (input_path.empty()) throw std::invalid_argument("Empty --input path");
        } else if (arg == "--auto-solve") {
            auto_solve = true;
        } else if (arg == "--tab" && i + 1 < argc) {
            initial_tab = robot::parse_number<int>(argv[++i], arg, 0, 2);
        } else if (arg == "--anim" && i + 1 < argc) {
            initial_anim = robot::parse_number<double>(argv[++i], arg, 0.0, 1.0);
        } else if (arg == "--screenshot" && i + 1 < argc) {
            screenshot_path = argv[++i];
        } else {
            throw std::invalid_argument("Unknown or incomplete argument: " + arg);
        }
    }

    if (input_path.empty()) {
        input_path = robot::bundled_path("data/small_n10/random_n10_seed42.csv");
        if (!std::filesystem::exists(robot::resource_root() / "data/small_n10/random_n10_seed42.csv")) {
            input_path = robot::bundled_path("data/small_n10/sample_demo.csv");
        }
    } else {
        input_path = robot::resolve_input(input_path);
    }

    sf::ContextSettings ctx;
    ctx.antiAliasingLevel = 4;
    sf::RenderWindow window(
        sf::VideoMode({1360u, 820u}),
        robot::gui::utf8_to_sf("机器人抓物训练最优路径规划 (题目 6)"),
        sf::Style::Default,
        sf::State::Windowed,
        ctx
    );
    window.setFramerateLimit(60);

    if (!ImGui::SFML::Init(window, false)) {
        std::cerr << "[robot_gui] Failed to initialize ImGui-SFML.\n";
        return 1;
    }

    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;

    sf::Font sfml_font;
    bool sfml_font_loaded = false;
    if (const auto font_path = find_cjk_font(); font_path.has_value()) {
        const std::string fp = font_path->string();
        io.Fonts->AddFontFromFileTTF(
            fp.c_str(),
            16.0f,
            nullptr,
            io.Fonts->GetGlyphRangesChineseFull()
        );
        sfml_font_loaded = sfml_font.openFromFile(*font_path);
    }
    if (!ImGui::SFML::UpdateFontTexture()) {
        std::cerr << "[robot_gui] Failed to upload ImGui font texture.\n";
        ImGui::SFML::Shutdown();
        return 1;
    }

    robot::gui::RobotGuiApp::apply_theme();
    robot::gui::RobotGuiApp app;
    const bool loaded = app.load_initial_file(input_path);
    if (!loaded && smoke_frames > 0) {
        std::cerr << "[robot_gui] Failed to load " << input_path << '\n';
        ImGui::SFML::Shutdown();
        return 1;
    }
    if (auto_solve && loaded) {
        app.run_default_demo_solve();
    }
    if (initial_tab >= 0) {
        app.set_active_tab(initial_tab);
    }
    if (initial_anim >= 0.0) {
        app.set_anim_preview(initial_anim);
    }

    int rendered_frames = 0;
    sf::Clock delta_clock;
    while (window.isOpen()) {
        const sf::Vector2u win_size = window.getSize();
        const float panel_w = std::min(468.0f, std::max(415.0f, static_cast<float>(win_size.x) * 0.33f));
        const sf::FloatRect canvas(
            {0.0f, 0.0f},
            {std::max(200.0f, static_cast<float>(win_size.x) - panel_w), static_cast<float>(win_size.y)}
        );
        const sf::FloatRect panel({canvas.size.x, 0.0f}, {panel_w, static_cast<float>(win_size.y)});

        while (const std::optional event = window.pollEvent()) {
            ImGui::SFML::ProcessEvent(window, *event);
            if (event->is<sf::Event::Closed>()) {
                window.close();
            } else if (const auto* resized = event->getIf<sf::Event::Resized>()) {
                const sf::FloatRect visible({0.f, 0.f}, {
                    static_cast<float>(resized->size.x),
                    static_cast<float>(resized->size.y),
                });
                window.setView(sf::View(visible));
            } else {
                app.handle_event(*event, canvas);
            }
        }

        const sf::Time dt = delta_clock.restart();
        ImGui::SFML::Update(window, dt);
        app.update(dt.asSeconds(), canvas);
        app.draw_side_panel(panel, canvas);

        window.clear(sf::Color(15, 19, 25));
        app.render(window, canvas, sfml_font_loaded ? &sfml_font : nullptr);
        ImGui::SFML::Render(window);

        ++rendered_frames;
        if (!screenshot_path.empty() && smoke_frames > 0 && rendered_frames == smoke_frames) {
            sf::Texture tex;
            if (tex.resize(window.getSize())) {
                tex.update(window);
                if (!tex.copyToImage().saveToFile(screenshot_path)) {
                    std::cerr << "[robot_gui] Failed to save screenshot: " << screenshot_path << '\n';
                }
            }
        }

        window.display();
        if (smoke_frames > 0 && rendered_frames >= smoke_frames) {
            window.close();
        }
    }

    ImGui::SFML::Shutdown();
    return 0;
} catch (const std::exception& ex) {
    std::cerr << "[robot_gui] " << ex.what() << '\n';
    return 1;
}
