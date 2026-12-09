# Multi-Robot Path Planning Lab (MAPF)

Ce projet est un laboratoire interactif de **planification de trajectoires multi-robots (MAPF)** écrit en C++20 avec SFML et Dear ImGui. Il permet de modéliser des grilles 2D avec obstacles, robots et objectifs (partagés ou dédiés), de modifier la carte en direct pendant la simulation grâce à un orchestrateur adaptatif temps réel, de générer ou sauvegarder des scénarios (`.mapf`), et de profiler puis comparer plusieurs algorithmes d'assignation et de planification sans collision.

---

## Compiler & Exécuter

### Prérequis
- Compilateur C++20 (`g++`, `clang++` ou MSVC), **CMake ≥ 3.16**, **Git** (SFML, Dear ImGui et ImGui-SFML sont téléchargés automatiquement via `FetchContent`).
- Sous Linux, installer les bibliothèques système SFML : `libx11-dev libxrandr-dev libudev-dev libgl1-mesa-dev libfreetype6-dev`.

### Build Release & Lancement
```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
```

- **Lancer le simulateur** :
  - Windows : `.\build\mapf.exe`
  - Linux / macOS : `./build/mapf`
- **Lancer les tests & benchmarks headless** :
  - Windows : `.\build\mapf_bench.exe`
  - Linux / macOS : `./build/mapf_bench`

### Contrôles rapides
- **Panneau latéral** : outils d'édition, `Play/Pause/Step`, vitesse, presets (`presets/`), générateur de cartes, métriques profiler & orchestrateur.
- **Souris sur la grille** : clic gauche = placer, clic droit = effacer, molette = zoom vers le curseur, clic milieu (ou `Alt + clic gauche`) = déplacer la caméra.
- **Raccourcis clavier** : `1–4` changer d'outil, `Space` Play/Pause, `R` replanification complète, `BackSpace` reset, `C` effacer la carte, `F11` plein écran.

---

## Algorithmes utilisés, idées & pistes de comparaison

### Briques actuellement implémentées
- **Champ de distances incrémental (`DistanceCache`)** : un BFS par objectif mis à jour de façon sélective par lots avec l'algorithme incrémental de **Ramalingam & Reps (1996)** (repli sur BFS complet si >30 % du champ est invalidé), troncature au plus ancien curseur et *time-slicing* par budget frame.
- **Assignation multi-objectifs (`GreedyAssigner`)** : insertion gloutonne en $O(G^2)$ (critère `{makespan, total}`) suivie d'une recherche locale (`relocate`, `swap`, `2-opt`) avec évaluation des deltas en $O(1)$, *warm-start* depuis les itinéraires précédents, budget *anytime* et élagage aux $K$ plus proches voisins au-delà de 40 objectifs.
- **Planification sans collision (`PrioritizedPlanner` + Space-Time A\*)** : planification séquentielle avec table de réservation sommets + arêtes (évite collisions frontales et croisements), et réparation locale d'un sous-ensemble de robots (`replanSubset`).
- **Orchestrateur adaptatif (`PlanOrchestrator`)** : hiérarchie à 4 niveaux (`L0` différer, `L1` réparation locale, `L2` replan chemins, `L3` ré-optimisation complète) pilotée par un index inverse des chemins, un *debounce* sur drag, un budget de dérive d'optimalité (`driftRatio`) et un *cooldown* adaptatif au temps de calcul.

### Algorithmes prévus à implémenter et comparer (lectures conseillées)
- **CBS (*Conflict-Based Search*)** — solveur optimal à deux niveaux résolvant les conflits par arbre de contraintes (là où `PrioritizedPlanner` peut échouer dans un couloir étroit) :
  - Sharon, Stern, Felner & Sturtevant (2015), *Conflict-Based Search for Optimal Multi-Agent Pathfinding*, Artificial Intelligence.
- **ECBS (*Enhanced CBS*)** — variante bornée sous-optimale (paramètre $w$) beaucoup plus rapide que CBS tout en garantissant une borne sur le coût :
  - Barer, Sharon, Stern & Felner (2014), *Suboptimal Variants of the Conflict-Based Search Algorithm for the Multi-Agent Pathfinding Problem*, SoCS.
- **WHCA\* (*Windowed Hierarchical Cooperative A\*)** — planification coopérative sur une fenêtre temporelle glissante, adaptée aux foules nombreuses en temps réel :
  - Silver (2005), *Cooperative Pathfinding*, AIIDE.
- **MAPF-LNS / MAPF-LNS2 (*Large Neighborhood Search*)** — améliore itérativement un plan initial en détruisant et replanifiant des sous-groupes de robots (*anytime*) :
  - Li, Chen, Harabor, Stuckey & Koenig (2021), *Anytime Multi-Agent Path Finding via Large Neighborhood Search*, IJCAI.
  - Li, Chen, Harabor, Stuckey & Koenig (2022), *MAPF-LNS2: Fast Repairing for Multi-Agent Path Finding via Large Neighborhood Search*, AAAI.
- **PIBT (*Priority Inheritance with Backtracking*)** — méthode réactive pas-à-pas très rapide pour grands nombres d'agents :
  - Okumura, Défago, Tamura & Banbara (2022), *Priority Inheritance with Backtracking for Iterative Multi-agent Path Finding*, Artificial Intelligence.
- **LaCAM (*Lazy Constraints Addition Search*)** — recherche de configurations extrêmement rapide sur cartes denses :
  - Okumura (2023), *LaCAM: Search-Based Algorithm for Quick Multi-Agent Pathfinding*, AAAI.
