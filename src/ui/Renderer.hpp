// ============================================================================
// ui/Renderer.hpp
// Dessine le World, les chemins, les robots animés et le HUD dans SFML.
// Ne MODIFIE jamais le World : il ne fait que lire.
// ============================================================================
#pragma once
#include <cstddef>
#include <optional>
#include <string_view>
#include <SFML/Graphics.hpp>
#include "core/World.hpp"
#include "sim/Profiler.hpp"
#include "sim/Simulation.hpp"

namespace mapf {

struct RenderUiState {
    FrameStats frameStats;
    std::string_view modeLabel;
    int editModeIndex = 0;            // 0=Wall, 1=Robot, 2=SharedGoal, 3=DedicatedGoal
    RobotId selectedRobot = ANY_ROBOT;
    std::optional<Cell> hoveredCell;
    float animTimeSec = 0.0f;
};

class Renderer {
public:
    static constexpr float HUD_HEIGHT = 76.f;

    explicit Renderer(float cellSize);

    void draw(sf::RenderTarget& target,
              const World& world,
              const Simulation& sim,
              const RenderUiState& ui);

    Cell worldToCell(sf::Vector2f worldPos) const;
    Cell pixelToCell(sf::Vector2i pixel) const;
    float cellSize() const { return cellSize_; }

private:
    static sf::Color robotColor(RobotId id);

    void drawGrid(sf::RenderTarget& t, const Grid& g);
    void drawHover(sf::RenderTarget& t, const World& w, const RenderUiState& ui);
    void drawGoals(sf::RenderTarget& t, const World& w, float animTimeSec);
    void drawPaths(sf::RenderTarget& t, const World& w, const Simulation& s);
    void drawRobots(sf::RenderTarget& t, const World& w, const Simulation& s, const RenderUiState& ui);
    void drawHud(sf::RenderTarget& t, const World& w, const Simulation& s, const RenderUiState& ui);

    float cellSize_;
    sf::VertexArray gridQuads_{sf::Quads};
    sf::VertexArray wallDetails_{sf::Quads};
    sf::VertexArray gridLines_{sf::Lines};
    int cachedGridW_ = 0;
    int cachedGridH_ = 0;
    std::size_t cachedWallJournal_ = static_cast<std::size_t>(-1);
    sf::Font font_;
    bool fontLoaded_ = false;
};

}  // namespace mapf
