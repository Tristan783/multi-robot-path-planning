// ============================================================================
// ui/App.hpp
// Possède la fenêtre SFML et la boucle principale :
//     while (fenêtre ouverte) { événements -> update simulation -> dessin }
// Il assemble World, Simulation, Renderer et InputHandler.
// ============================================================================
#pragma once
#include <SFML/Graphics.hpp>
#include "core/World.hpp"
#include "sim/Simulation.hpp"
#include "ui/InputHandler.hpp"
#include "ui/Renderer.hpp"

namespace mapf {

class App {
public:
    App(int gridW, int gridH, float cellSize);
    void run();

private:
    // Ordre de déclaration = ordre d'initialisation : world_ avant sim_, etc.
    World world_;
    Simulation sim_;
    Renderer renderer_;
    InputHandler input_;
    sf::RenderWindow window_;
};

}  // namespace mapf
