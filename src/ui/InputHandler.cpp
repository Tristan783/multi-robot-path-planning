#include "ui/InputHandler.hpp"

namespace mapf {

void InputHandler::handleEvent(const sf::Event& e) {
    switch (e.type) {
        case sf::Event::MouseButtonPressed: onMousePressed(e.mouseButton); break;
        case sf::Event::KeyPressed:         onKeyPressed(e.key);           break;
        default: break;
    }
}

void InputHandler::onMousePressed(const sf::Event::MouseButtonEvent& m) {
    Cell c = renderer_.pixelToCell({m.x, m.y});
    // DONE : selon mode_ et m.button (Left / Right) :
    //   Wall -> world_.grid().setBlocked(c, left)
    //   Robot -> world_.addRobot(c) / removeAt(c)
    //   SharedGoal -> world_.addGoal(c, ANY_ROBOT)
    //   DedicatedGoal -> si pas de selectedRobot_ : sélectionner le robot sous le clic ;
    //                    sinon addGoal(c, selectedRobot_)
    // Après toute modification : probablement sim_.replan() (temps réel !).
    if (mode_ == EditMode::Wall) {
        if (m.button == sf::Mouse::Left) {
            world_.grid().setBlocked(c, true);
        } else if (m.button == sf::Mouse::Right) {
            world_.grid().setBlocked(c, false);
        }
    } else if (mode_ == EditMode::Robot) {
        if (m.button == sf::Mouse::Left) {
            world_.addRobot(c);
        } else if (m.button == sf::Mouse::Right) {
            world_.removeAt(c);
        }
    } else if (mode_ == EditMode::SharedGoal) {
        if (m.button == sf::Mouse::Left) {
            world_.addGoal(c, ANY_ROBOT);
        } else if (m.button == sf::Mouse::Right) {
            world_.removeAt(c);
        }
    } else if (mode_ == EditMode::DedicatedGoal) {
        if (selectedRobot_ == ANY_ROBOT) {
            auto robotIdOpt = world_.robotAt(c);
            if (robotIdOpt.has_value()) {
                selectedRobot_ = robotIdOpt.value();
            }
        } else {
            if (m.button == sf::Mouse::Left) {
                world_.addGoal(c, selectedRobot_);
                selectedRobot_ = ANY_ROBOT;
            } else if (m.button == sf::Mouse::Right) {
                world_.removeAt(c);
                selectedRobot_ = ANY_ROBOT;
            }
        }
    }
    sim_.replan();
}

void InputHandler::onKeyPressed(const sf::Event::KeyEvent& k) {
    switch (k.code) {
        case sf::Keyboard::Num1: mode_ = EditMode::Wall;          break;
        case sf::Keyboard::Num2: mode_ = EditMode::Robot;         break;
        case sf::Keyboard::Num3: mode_ = EditMode::SharedGoal;    break;
        case sf::Keyboard::Num4: mode_ = EditMode::DedicatedGoal; break;
        case sf::Keyboard::Space:     sim_.setRunning(!sim_.isRunning()); break;
        case sf::Keyboard::R:         sim_.replan(); break;
        case sf::Keyboard::BackSpace: sim_.reset();  break;
        // TODO : C = effacer tout, touche pour changer d'algo (setPlanner)...
        default: break;
    }
}

}  // namespace mapf
