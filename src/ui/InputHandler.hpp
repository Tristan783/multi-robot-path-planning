#pragma once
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

    void handleEvent(const sf::Event& e);
    EditMode mode() const { return mode_; }

private:
    void onMousePressed(const sf::Event::MouseButtonEvent& m);
    void onKeyPressed(const sf::Event::KeyEvent& k);
    // TODO : gérer aussi le "drag" (maintenir le clic pour peindre des murs) -> MouseMoved.

    World& world_;
    Simulation& sim_;
    const Renderer& renderer_;
    EditMode mode_ = EditMode::Wall;
    RobotId selectedRobot_ = ANY_ROBOT;   // pour le mode DedicatedGoal
};

}  // namespace mapf
