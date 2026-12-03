// ============================================================================
// ui/Renderer.hpp
// Dessine le World (et les chemins prévus) dans une fenêtre SFML.
// Ne MODIFIE jamais le World : il ne fait que lire.
// À apprendre côté SFML : sf::RenderWindow, sf::RectangleShape, sf::CircleShape,
//   sf::Text + sf::Font (pour les labels / HUD), sf::VertexArray (pour les lignes de chemin).
// Doc : https://www.sfml-dev.org/tutorials/2.6/  (sections "Graphics")
// ============================================================================
#pragma once
#include <SFML/Graphics.hpp>
#include "core/World.hpp"
#include "sim/Simulation.hpp"

namespace mapf {

class Renderer {
public:
    explicit Renderer(float cellSize) : cellSize_(cellSize) {}

    void draw(sf::RenderTarget& target, const World& world, const Simulation& sim);

    // Conversion pixel <-> case (utile pour la souris dans InputHandler).
    Cell pixelToCell(sf::Vector2i pixel) const;
    float cellSize() const { return cellSize_; }

private:
    void drawGrid(sf::RenderTarget& t, const Grid& g);
    void drawGoals(sf::RenderTarget& t, const World& w);
    void drawRobots(sf::RenderTarget& t, const World& w);
    void drawPaths(sf::RenderTarget& t, const Simulation& s);
    // void drawHud(...);   // TODO : mode courant, temps, algo, FPS...

    float cellSize_;
    // Idée : une couleur par robot ; objectifs dédiés = même couleur que leur robot,
    //        objectifs partagés = gris/blanc.
};

}  // namespace mapf
