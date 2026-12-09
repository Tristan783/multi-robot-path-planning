#include "ui/App.hpp"
#include <imgui-SFML.h>
#include <imgui.h>
#include <algorithm>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif

namespace mapf {

App::App(int gridW, int gridH, float cellSize)
    : world_(gridW, gridH),
      sim_(world_),
      renderer_(cellSize),
      input_(world_, sim_, renderer_) {
    sidebar_.init();

    sf::ContextSettings settings;
    settings.antialiasingLevel = 8;

    const sf::VideoMode desktop = sf::VideoMode::getDesktopMode();
    const unsigned initW = std::max(1280u, static_cast<unsigned>(desktop.width * 0.92f));
    const unsigned initH = std::max(720u, static_cast<unsigned>(desktop.height * 0.88f));

    window_.create(sf::VideoMode(initW, initH),
                   "Multi-Robot Path Planning Lab",
                   sf::Style::Default,
                   settings);
    window_.setFramerateLimit(60);

#ifdef _WIN32
    ShowWindow(window_.getSystemHandle(), SW_MAXIMIZE);
#endif

    if (ImGui::SFML::Init(window_, false)) {
        ImGuiIO& io = ImGui::GetIO();
        const char* fontCandidates[] = {
            "C:/Windows/Fonts/segoeui.ttf",
            "C:/Windows/Fonts/arial.ttf",
            "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        };
        bool fontLoaded = false;
        for (const char* path : fontCandidates) {
            if (io.Fonts->AddFontFromFileTTF(path, 17.0f) != nullptr) {
                fontLoaded = true;
                break;
            }
        }
        if (!fontLoaded) {
            io.Fonts->AddFontDefault();
        }
        (void)ImGui::SFML::UpdateFontTexture();
        imguiInitialized_ = true;
        sidebar_.applyTheme();
    }

    resetCameraToGrid();
}

App::~App() {
    if (imguiInitialized_) {
        ImGui::SFML::Shutdown(window_);
        imguiInitialized_ = false;
    }
}

void App::updateCameraViewport(unsigned winW, unsigned winH) {
    if (winW == 0 || winH == 0) return;

    const float fw = static_cast<float>(winW);
    const float fh = static_cast<float>(winH);
    const float sidebarW = std::min(SidebarUI::SIDEBAR_WIDTH, fw * 0.5f);
    const float canvasW = std::max(64.f, fw - sidebarW);

    gridView_.setViewport(sf::FloatRect(0.f, 0.f, canvasW / fw, 1.f));
    gridView_.setSize(canvasW / camZoom_, fh / camZoom_);
    gridView_.setCenter(camCenter_);
}

void App::resetCameraToGrid() {
    const unsigned winW = window_.getSize().x;
    const unsigned winH = window_.getSize().y;
    if (winW == 0 || winH == 0) return;

    const float fw = static_cast<float>(winW);
    const float fh = static_cast<float>(winH);
    const float sidebarW = std::min(SidebarUI::SIDEBAR_WIDTH, fw * 0.5f);
    const float canvasW = std::max(64.f, fw - sidebarW);

    const float gridWpx = static_cast<float>(world_.grid().width()) * renderer_.cellSize();
    const float gridHpx = static_cast<float>(world_.grid().height()) * renderer_.cellSize();

    camCenter_ = {gridWpx * 0.5f, gridHpx * 0.5f};
    camZoom_ = std::clamp(std::min((canvasW * 0.94f) / gridWpx,
                                   (fh * 0.94f) / gridHpx),
                          0.15f, 4.0f);
    updateCameraViewport(winW, winH);
}

void App::run() {
    sf::Clock clock;
    while (window_.isOpen()) {
        const sf::Time dtTime = clock.restart();
        const double dt = dtTime.asSeconds();
        frameStats_.frame.record(dt * 1000.0);
        ++fpsFrames_;
        fpsAccumSec_ += dt;
        if (fpsAccumSec_ >= 0.25) {
            frameStats_.fps = static_cast<double>(fpsFrames_) / fpsAccumSec_;
            fpsFrames_ = 0;
            fpsAccumSec_ = 0.0;
        }

        const ImGuiIO& io = ImGui::GetIO();

        sf::Event e;
        while (window_.pollEvent(e)) {
            if (imguiInitialized_) {
                ImGui::SFML::ProcessEvent(window_, e);
            }

            if (e.type == sf::Event::Closed) {
                window_.close();
                continue;
            }
            if (e.type == sf::Event::Resized) {
                if (needsInitialFit_) {
                    resetCameraToGrid();
                    needsInitialFit_ = false;
                } else {
                    updateCameraViewport(e.size.width, e.size.height);
                }
                continue;
            }

            // Toujours relâcher drag & pan même si le curseur est passé sur ImGui
            if (e.type == sf::Event::MouseButtonReleased) {
                if (e.mouseButton.button == sf::Mouse::Middle ||
                    e.mouseButton.button == sf::Mouse::Left) {
                    isPanning_ = false;
                }
                input_.endDrag();
                continue;
            }

            if (e.type == sf::Event::MouseMoved && isPanning_) {
                const sf::Vector2i cur{e.mouseMove.x, e.mouseMove.y};
                const sf::Vector2i delta = cur - lastPanPixel_;
                camCenter_.x -= static_cast<float>(delta.x) / camZoom_;
                camCenter_.y -= static_cast<float>(delta.y) / camZoom_;
                lastPanPixel_ = cur;
                gridView_.setCenter(camCenter_);
                continue;
            }

            const bool isMouseEvent =
                e.type == sf::Event::MouseMoved ||
                e.type == sf::Event::MouseButtonPressed ||
                e.type == sf::Event::MouseWheelScrolled;
            if (isMouseEvent && io.WantCaptureMouse) {
                input_.clearHover();
                continue;
            }

            if (e.type == sf::Event::MouseWheelScrolled &&
                e.mouseWheelScroll.wheel == sf::Mouse::VerticalWheel) {
                const sf::Vector2i px{e.mouseWheelScroll.x, e.mouseWheelScroll.y};
                const sf::Vector2f before = window_.mapPixelToCoords(px, gridView_);
                const float factor = (e.mouseWheelScroll.delta > 0.f) ? 1.12f : (1.f / 1.12f);
                camZoom_ = std::clamp(camZoom_ * factor, 0.15f, 6.0f);
                updateCameraViewport(window_.getSize().x, window_.getSize().y);
                const sf::Vector2f after = window_.mapPixelToCoords(px, gridView_);
                camCenter_ += (before - after);
                gridView_.setCenter(camCenter_);
                continue;
            }

            if (e.type == sf::Event::MouseButtonPressed &&
                (e.mouseButton.button == sf::Mouse::Middle ||
                 (e.mouseButton.button == sf::Mouse::Left &&
                  (sf::Keyboard::isKeyPressed(sf::Keyboard::LAlt) ||
                   sf::Keyboard::isKeyPressed(sf::Keyboard::RAlt))))) {
                isPanning_ = true;
                lastPanPixel_ = {e.mouseButton.x, e.mouseButton.y};
                continue;
            }

            const bool isKeyEvent =
                e.type == sf::Event::KeyPressed || e.type == sf::Event::KeyReleased;
            if (isKeyEvent && io.WantCaptureKeyboard) {
                continue;
            }

            input_.handleEvent(e, window_, gridView_);
        }

        if (imguiInitialized_) {
            ImGui::SFML::Update(window_, dtTime);
            const SidebarActions actions = sidebar_.draw(
                window_.getSize().x, window_.getSize().y,
                world_, sim_, input_, frameStats_);

            if (actions.worldReplaced) {
                sim_.onWorldReplaced();
                resetCameraToGrid();
            }
            if (actions.fitView) {
                resetCameraToGrid();
            }
        }

        {
            ScopedTimer t(frameStats_.simUpdate);
            sim_.update(dt);
        }
        {
            ScopedTimer t(frameStats_.render);
            window_.clear(sf::Color(15, 18, 25));
            window_.setView(gridView_);

            RenderUiState ui;
            ui.editModeIndex = static_cast<int>(input_.mode());
            ui.selectedRobot = input_.selectedRobot();
            ui.hoveredCell = input_.hoveredCell();
            ui.animTimeSec = animClock_.getElapsedTime().asSeconds();
            renderer_.draw(window_, world_, sim_, ui);

            window_.setView(window_.getDefaultView());
            if (imguiInitialized_) {
                ImGui::SFML::Render(window_);
            }
        }
        window_.display();
    }
}

}  // namespace mapf
