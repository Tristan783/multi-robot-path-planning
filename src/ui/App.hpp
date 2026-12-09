// ============================================================================
// ui/App.hpp
// Possède la fenêtre SFML, le panneau latéral ImGui, la caméra grille et
// la boucle principale.
// ============================================================================
#pragma once
#include <SFML/Graphics.hpp>
#include "core/World.hpp"
#include "sim/Profiler.hpp"
#include "sim/Simulation.hpp"
#include "ui/InputHandler.hpp"
#include "ui/Renderer.hpp"
#include "ui/SidebarUI.hpp"

namespace mapf {

class App {
public:
    App(int gridW, int gridH, float cellSize);
    ~App();
    void run();

private:
    void createWindow(bool fullscreen);
    void updateCameraViewport(unsigned winW, unsigned winH);
    void resetCameraToGrid();

    // Ordre de déclaration = ordre d'initialisation : world_ avant sim_, etc.
    World world_;
    Simulation sim_;
    Renderer renderer_;
    InputHandler input_;
    SidebarUI sidebar_;
    sf::RenderWindow window_;

    sf::View gridView_;
    sf::Vector2f camCenter_{0.f, 0.f};
    float camZoom_ = 1.f;
    bool isPanning_ = false;
    sf::Vector2i lastPanPixel_{0, 0};

    bool fullscreen_ = false;
    bool imguiInitialized_ = false;
    FrameStats frameStats_;
    int fpsFrames_ = 0;
    double fpsAccumSec_ = 0.0;
    sf::Clock animClock_;
};

}  // namespace mapf
