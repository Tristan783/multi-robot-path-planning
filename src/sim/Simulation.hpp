// ============================================================================
// sim/Simulation.hpp
// Fait vivre le World dans le temps. Fait le lien entre :
//    World  +  GoalAssigner  +  Planner   ->  plans  ->  positions des robots à chaque tick
// L'UI appelle update(dt) à chaque frame ; la simulation avance d'un pas de temps
// discret toutes les `secondsPerStep` secondes (pour voir les robots bouger de façon fluide).
// Elle ne dessine rien (pas de SFML ici).
// ============================================================================
#pragma once
#include <memory>
#include <vector>
#include "core/World.hpp"
#include "planning/GoalAssigner.hpp"
#include "planning/Planner.hpp"

namespace mapf {

class Simulation {
public:
    explicit Simulation(World& world);

    // Calcule affectations + chemins à partir de l'état actuel du monde.
    void replan();

    // Avance le temps réel de dt secondes ; fait un step() si assez de temps s'est écoulé.
    void update(double dtSeconds);

    // Avance d'un pas de temps discret : robot.pos = plan[t+1].
    void step();

    // Remet le temps à 0 et les robots à leur départ.
    void reset();

    void setRunning(bool r) { running_ = r; }
    bool isRunning() const  { return running_; }
    Time currentTime() const { return time_; }
    void setSecondsPerStep(double s) { secondsPerStep_ = s; }

    // Pour que le Renderer puisse dessiner les trajectoires prévues.
    const std::vector<Path>& plans() const { return plans_; }

    // Permet de changer d'algo à chaud (touche clavier dans l'UI).
    void setPlanner(std::unique_ptr<Planner> p) { planner_ = std::move(p); }

private:
    World& world_;
    std::unique_ptr<GoalAssigner> assigner_;
    std::unique_ptr<Planner> planner_;
    std::vector<Path> plans_;
    Time time_ = 0;
    bool running_ = false;
    double accumulator_ = 0.0;
    double secondsPerStep_ = 0.3;
};

}  // namespace mapf
