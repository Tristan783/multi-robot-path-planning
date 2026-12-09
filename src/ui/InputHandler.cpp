#include "ui/InputHandler.hpp"

namespace mapf {

const char* InputHandler::modeName() const {
    switch (mode_) {
        case EditMode::Wall:          return "Wall";
        case EditMode::Robot:         return "Robot";
        case EditMode::SharedGoal:    return "SharedGoal";
        case EditMode::DedicatedGoal: return "DedicatedGoal";
    }
    return "Unknown";
}

void InputHandler::endDrag() {
    lastDragCell_.reset();
    sim_.setUserEditing(false);
}

void InputHandler::handleEvent(const sf::Event& e,
                               const sf::RenderTarget& target,
                               const sf::View& gridView) {
    switch (e.type) {
        case sf::Event::MouseMoved:          onMouseMoved(e.mouseMove, target, gridView);     break;
        case sf::Event::MouseButtonPressed:  onMousePressed(e.mouseButton, target, gridView); break;
        case sf::Event::MouseButtonReleased: onMouseReleased(e.mouseButton);                  break;
        case sf::Event::MouseLeft:           hoveredCell_.reset();                            break;
        case sf::Event::KeyPressed:          onKeyPressed(e.key);                             break;
        default: break;
    }
}

bool InputHandler::applyEditAt(Cell c, sf::Mouse::Button button) {
    switch (mode_) {
        case EditMode::Wall: {
            if (button != sf::Mouse::Left && button != sf::Mouse::Right) return false;
            const bool blocked = (button == sf::Mouse::Left);
            if (world_.grid().setBlocked(c, blocked)) {
                sim_.onWallChanged(c, blocked);
                return true;
            }
            return false;
        }
        case EditMode::Robot: {
            bool changed = false;
            if (button == sf::Mouse::Left)       changed = world_.addRobot(c);
            else if (button == sf::Mouse::Right) changed = world_.removeAt(c);
            if (changed) sim_.onRobotChanged();
            return changed;
        }
        case EditMode::SharedGoal: {
            bool changed = false;
            if (button == sf::Mouse::Left)       changed = world_.addGoal(c, ANY_ROBOT);
            else if (button == sf::Mouse::Right) changed = world_.removeAt(c);
            if (changed) sim_.onGoalChanged();
            return changed;
        }
        case EditMode::DedicatedGoal: {
            if (selectedRobot_ == ANY_ROBOT) return false;
            if (button == sf::Mouse::Left) {
                if (world_.addGoal(c, selectedRobot_)) {
                    sim_.onGoalChanged();
                    return true;
                }
                return false;
            }
            if (button == sf::Mouse::Right) {
                const bool changed = world_.removeAt(c);
                selectedRobot_ = ANY_ROBOT;
                if (changed) sim_.onGoalChanged();
                return changed;
            }
            return false;
        }
    }
    return false;
}

void InputHandler::onMousePressed(const sf::Event::MouseButtonEvent& m,
                                  const sf::RenderTarget& target,
                                  const sf::View& gridView) {
    if (m.button != sf::Mouse::Left && m.button != sf::Mouse::Right) return;

    const sf::Vector2f worldPos = target.mapPixelToCoords({m.x, m.y}, gridView);
    const Cell c = renderer_.worldToCell(worldPos);
    hoveredCell_ = world_.grid().inBounds(c) ? std::optional<Cell>(c) : std::nullopt;
    lastDragCell_ = c;
    sim_.setUserEditing(true);

    if (mode_ == EditMode::DedicatedGoal) {
        if (auto robotIdOpt = world_.robotAt(c); robotIdOpt.has_value()) {
            selectedRobot_ = *robotIdOpt;
            return;
        }
    }

    applyEditAt(c, m.button);
}

void InputHandler::onMouseReleased(const sf::Event::MouseButtonEvent& /*m*/) {
    endDrag();
}

void InputHandler::onKeyPressed(const sf::Event::KeyEvent& k) {
    switch (k.code) {
        case sf::Keyboard::Num1: mode_ = EditMode::Wall;          break;
        case sf::Keyboard::Num2: mode_ = EditMode::Robot;         break;
        case sf::Keyboard::Num3: mode_ = EditMode::SharedGoal;    break;
        case sf::Keyboard::Num4: mode_ = EditMode::DedicatedGoal; break;
        case sf::Keyboard::Space:     sim_.setRunning(!sim_.isRunning()); break;
        case sf::Keyboard::R:         sim_.forceFullReplan(); break;
        case sf::Keyboard::BackSpace: sim_.reset();  break;
        case sf::Keyboard::C:
            world_.clear();
            sim_.invalidatePlans();
            sim_.clearItineraries();
            sim_.resetStats();
            selectedRobot_ = ANY_ROBOT;
            break;
        default: break;
    }
}

void InputHandler::onMouseMoved(const sf::Event::MouseMoveEvent& m,
                                const sf::RenderTarget& target,
                                const sf::View& gridView) {
    const sf::Vector2f worldPos = target.mapPixelToCoords({m.x, m.y}, gridView);
    const Cell c = renderer_.worldToCell(worldPos);
    hoveredCell_ = world_.grid().inBounds(c) ? std::optional<Cell>(c) : std::nullopt;

    sf::Mouse::Button activeButton;
    if (sf::Mouse::isButtonPressed(sf::Mouse::Left)) {
        activeButton = sf::Mouse::Left;
    } else if (sf::Mouse::isButtonPressed(sf::Mouse::Right)) {
        activeButton = sf::Mouse::Right;
    } else {
        return;
    }

    if (lastDragCell_.has_value() && *lastDragCell_ == c) {
        return;
    }
    lastDragCell_ = c;

    applyEditAt(c, activeButton);
}

}  // namespace mapf
