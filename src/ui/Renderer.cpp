#include "ui/Renderer.hpp"
#include <cstddef>
#include <cmath>

namespace mapf {

void Renderer::draw(sf::RenderTarget& target, const World& world, const Simulation& sim) {
    target.clear(sf::Color(30, 30, 35));
    drawGrid(target, world.grid());
    drawGoals(target, world);
    drawPaths(target, sim);
    drawRobots(target, world);
}

Cell Renderer::pixelToCell(sf::Vector2i pixel) const {
    return Cell{static_cast<int>(pixel.x / cellSize_), static_cast<int>(pixel.y / cellSize_)};
}

void Renderer::drawGrid(sf::RenderTarget& t, const Grid& g) {
    // DONE : pour chaque case, un sf::RectangleShape (obstacle = foncé / libre = clair, avec bordure).
    //        (Optimisation plus tard : un seul sf::VertexArray pour toute la grille.)
    for (int y = 0; y < g.height(); ++y) {
        for (int x = 0; x < g.width(); ++x) {
            Cell c{x, y};
            sf::RectangleShape rect(sf::Vector2f(cellSize_, cellSize_));
            rect.setPosition(x * cellSize_, y * cellSize_);
            if (g.isBlocked(c)) {
                rect.setFillColor(sf::Color(50, 50, 50)); // Obstacle
            } else {
                rect.setFillColor(sf::Color(200, 200, 200)); // Free space
            }
            rect.setOutlineThickness(1);
            rect.setOutlineColor(sf::Color(100, 100, 100));
            t.draw(rect);
        }
    }
}

void Renderer::drawGoals(sf::RenderTarget& t, const World& w)  {
    for (const Goal& goal : w.goals()) {
        sf::CircleShape circle(cellSize_ / 4);
        circle.setPosition(goal.pos.x * cellSize_ + cellSize_ / 4, goal.pos.y * cellSize_ + cellSize_ / 4);
        if (goal.owner == ANY_ROBOT) {
            circle.setFillColor(sf::Color(150, 150, 150));
        } else {
            int r = (goal.owner * 50) % 256;
            int g = (goal.owner * 80) % 256;
            int b = (goal.owner * 110) % 256;
            circle.setFillColor(sf::Color(r, g, b));
        }
        t.draw(circle);
    }

}
void Renderer::drawRobots(sf::RenderTarget& t, const World& w) { 
    for (const Robot& robot : w.robots()) {
        sf::CircleShape circle(cellSize_ / 3);
        circle.setPosition(robot.pos.x * cellSize_ + cellSize_ / 6, robot.pos.y * cellSize_ + cellSize_ / 6);
        int r = (robot.id * 50) % 256;
        int g = (robot.id * 80) % 256;
        int b = (robot.id * 110) % 256;
        circle.setFillColor(sf::Color(r, g, b));
        t.draw(circle);
    }
}
void Renderer::drawPaths(sf::RenderTarget& t, const Simulation& s) {
    const float thickness = 4.f; // épaisseur en pixels, à ajuster

    const auto& plans = s.plans();
    for (std::size_t robotIndex = 0; robotIndex < plans.size(); ++robotIndex) {
        const Path& path = plans[robotIndex];
        if (path.size() < 2) continue;

        const int idx = static_cast<int>(robotIndex);
        sf::Color color(
            (idx * 50) % 256,
            (idx * 80) % 256,
            (idx * 110) % 256
        );

        sf::VertexArray quads(sf::Quads);

        for (std::size_t i = 0; i + 1 < path.size(); ++i) {
            sf::Vector2f p1(path[i].x * cellSize_ + cellSize_ / 2.f,
                            path[i].y * cellSize_ + cellSize_ / 2.f);
            sf::Vector2f p2(path[i + 1].x * cellSize_ + cellSize_ / 2.f,
                            path[i + 1].y * cellSize_ + cellSize_ / 2.f);

            sf::Vector2f dir = p2 - p1;
            float len = std::sqrt(dir.x * dir.x + dir.y * dir.y);
            if (len == 0.f) continue;

            sf::Vector2f offset(-dir.y / len * thickness / 2.f,
                                 dir.x / len * thickness / 2.f);

            quads.append(sf::Vertex(p1 + offset, color));
            quads.append(sf::Vertex(p2 + offset, color));
            quads.append(sf::Vertex(p2 - offset, color));
            quads.append(sf::Vertex(p1 - offset, color));
        }

        t.draw(quads);
    }
}

}  // namespace mapf
