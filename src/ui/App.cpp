#include "ui/App.hpp"

namespace mapf {

App::App(int gridW, int gridH, float cellSize)
    : world_(gridW, gridH),
      sim_(world_),
      renderer_(cellSize),
      input_(world_, sim_, renderer_),
      logicalW_(static_cast<float>(gridW) * cellSize),
      logicalH_(static_cast<float>(gridH) * cellSize + Renderer::HUD_HEIGHT) {
    createWindow(false);
}

void App::createWindow(bool fullscreen) {
    sf::ContextSettings settings;
    settings.antialiasingLevel = 8;

    const sf::VideoMode mode = fullscreen
        ? sf::VideoMode::getDesktopMode()
        : sf::VideoMode(static_cast<unsigned>(logicalW_),
                        static_cast<unsigned>(logicalH_));
    const sf::Uint32 style = fullscreen ? sf::Style::Fullscreen : sf::Style::Default;

    window_.create(mode, "Multi-robot path planning", style, settings);
    window_.setFramerateLimit(60);
    fullscreen_ = fullscreen;
    updateLetterboxView(window_.getSize().x, window_.getSize().y);
}

void App::updateLetterboxView(unsigned winW, unsigned winH) {
    if (winW == 0 || winH == 0) return;

    sf::View view(sf::FloatRect(0.f, 0.f, logicalW_, logicalH_));
    const float winRatio = static_cast<float>(winW) / static_cast<float>(winH);
    const float viewRatio = logicalW_ / logicalH_;

    float sizeX = 1.f;
    float sizeY = 1.f;
    float posX = 0.f;
    float posY = 0.f;

    if (winRatio > viewRatio) {
        sizeX = viewRatio / winRatio;
        posX = (1.f - sizeX) * 0.5f;
    } else {
        sizeY = winRatio / viewRatio;
        posY = (1.f - sizeY) * 0.5f;
    }

    view.setViewport(sf::FloatRect(posX, posY, sizeX, sizeY));
    window_.setView(view);
}

void App::run() {
    sf::Clock clock;
    while (window_.isOpen()) {
        const double dt = clock.restart().asSeconds();
        frameStats_.frame.record(dt * 1000.0);
        ++fpsFrames_;
        fpsAccumSec_ += dt;
        if (fpsAccumSec_ >= 0.25) {
            frameStats_.fps = static_cast<double>(fpsFrames_) / fpsAccumSec_;
            fpsFrames_ = 0;
            fpsAccumSec_ = 0.0;
        }

        sf::Event e;
        while (window_.pollEvent(e)) {
            if (e.type == sf::Event::Closed) {
                window_.close();
                continue;
            }
            if (e.type == sf::Event::Resized) {
                updateLetterboxView(e.size.width, e.size.height);
                continue;
            }
            if (e.type == sf::Event::KeyPressed && e.key.code == sf::Keyboard::F11) {
                createWindow(!fullscreen_);
                continue;
            }
            input_.handleEvent(e, window_);
        }
        {
            ScopedTimer t(frameStats_.simUpdate);
            sim_.update(dt);
        }
        {
            ScopedTimer t(frameStats_.render);
            window_.clear(sf::Color(12, 15, 22));
            RenderUiState ui;
            ui.frameStats = frameStats_;
            ui.modeLabel = input_.modeName();
            ui.editModeIndex = static_cast<int>(input_.mode());
            ui.selectedRobot = input_.selectedRobot();
            ui.hoveredCell = input_.hoveredCell();
            ui.animTimeSec = animClock_.getElapsedTime().asSeconds();
            renderer_.draw(window_, world_, sim_, ui);
        }
        window_.display();
    }
}

}  // namespace mapf
