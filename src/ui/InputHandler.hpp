#pragma once
#include <optional>
#include <SFML/Graphics/RenderTarget.hpp>
#include <SFML/Window/Event.hpp>
#include "core/World.hpp"
#include "sim/Simulation.hpp"
#include "ui/Renderer.hpp"

namespace mapf {

enum class EditMode { Wall, Robot, SharedGoal, DedicatedGoal };

class InputHandler {
public:
    InputHandler(World& world, Simulation& sim, const Renderer& renderer)
        : world_(world), sim_(sim), renderer_(renderer) {}

    void handleEvent(const sf::Event& e, const sf::RenderTarget& target);
    EditMode mode() const { return mode_; }
    const char* modeName() const;
    RobotId selectedRobot() const { return selectedRobot_; }
    std::optional<Cell> hoveredCell() const { return hoveredCell_; }

private:
    void onMousePressed(const sf::Event::MouseButtonEvent& m, const sf::RenderTarget& target);
    void onMouseReleased(const sf::Event::MouseButtonEvent& m);
    void onKeyPressed(const sf::Event::KeyEvent& k);
    void onMouseMoved(const sf::Event::MouseMoveEvent& m, const sf::RenderTarget& target);
    bool applyEditAt(Cell c, sf::Mouse::Button button);

    World& world_;
    Simulation& sim_;
    const Renderer& renderer_;
    EditMode mode_ = EditMode::Wall;
    RobotId selectedRobot_ = ANY_ROBOT;   // pour le mode DedicatedGoal
    std::optional<Cell> lastDragCell_;
    std::optional<Cell> hoveredCell_;
};

}  // namespace mapf
