// ============================================================================
// ui/App.hpp
// Possède la fenêtre SFML et la boucle principale :
//     while (fenêtre ouverte) { événements -> update simulation -> dessin }
// Il assemble World, Simulation, Renderer et InputHandler.
// ============================================================================
#pragma once
#include <SFML/Graphics.hpp>
#include "core/World.hpp"
#include "sim/Profiler.hpp"
#include "sim/Simulation.hpp"
#include "ui/InputHandler.hpp"
#include "ui/Renderer.hpp"

namespace mapf {

class App {
public:
    App(int gridW, int gridH, float cellSize);
    void run();

private:
    void createWindow(bool fullscreen);
    void updateLetterboxView(unsigned winW, unsigned winH);

    // Ordre de déclaration = ordre d'initialisation : world_ avant sim_, etc.
    World world_;
    Simulation sim_;
    Renderer renderer_;
    InputHandler input_;
    sf::RenderWindow window_;
    float logicalW_ = 0.f;
    float logicalH_ = 0.f;
    bool fullscreen_ = false;
    FrameStats frameStats_;
    int fpsFrames_ = 0;
    double fpsAccumSec_ = 0.0;
    sf::Clock animClock_;
};

}  // namespace mapf
