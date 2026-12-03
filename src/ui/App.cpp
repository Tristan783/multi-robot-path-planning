#include "ui/App.hpp"

namespace mapf {

App::App(int gridW, int gridH, float cellSize)
    : world_(gridW, gridH),
      sim_(world_),
      renderer_(cellSize),
      input_(world_, sim_, renderer_),
      window_(sf::VideoMode(static_cast<unsigned>(gridW * cellSize),
                            static_cast<unsigned>(gridH * cellSize)),
              "Multi-robot path planning") {
    window_.setFramerateLimit(60);
}

void App::run() {
    sf::Clock clock;
    while (window_.isOpen()) {
        sf::Event e;
        while (window_.pollEvent(e)) {
            if (e.type == sf::Event::Closed) window_.close();
            input_.handleEvent(e);
        }
        sim_.update(clock.restart().asSeconds());
        renderer_.draw(window_, world_, sim_);
        window_.display();
    }
}

}  // namespace mapf
