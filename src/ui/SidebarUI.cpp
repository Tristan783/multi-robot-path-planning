#include "ui/SidebarUI.hpp"
#include "ui/Renderer.hpp"
#include <imgui.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <string>

namespace mapf {

void SidebarUI::init() {
    presetsDir_ = resolvePresetsDir();
    ensureDefaultPresets(presetsDir_);
    refreshPresets();
}

void SidebarUI::refreshPresets() {
    presets_ = listPresets(presetsDir_);
    if (selectedPresetIdx_ >= static_cast<int>(presets_.size())) {
        selectedPresetIdx_ = -1;
    }
}

void SidebarUI::applyTheme() {
    ImGuiStyle& style = ImGui::GetStyle();
    style.WindowRounding    = 0.f;
    style.ChildRounding     = 5.f;
    style.FrameRounding     = 4.f;
    style.GrabRounding      = 4.f;
    style.ScrollbarRounding = 4.f;
    style.WindowPadding     = ImVec2(14.f, 12.f);
    style.FramePadding      = ImVec2(10.f, 6.f);
    style.ItemSpacing       = ImVec2(8.f, 7.f);
    style.ScrollbarSize     = 11.f;

    ImVec4* c = style.Colors;
    c[ImGuiCol_WindowBg]             = ImVec4(0.090f, 0.098f, 0.118f, 1.00f); // #17191E
    c[ImGuiCol_ChildBg]              = ImVec4(0.122f, 0.133f, 0.161f, 1.00f); // #1F2229
    c[ImGuiCol_PopupBg]              = ImVec4(0.122f, 0.133f, 0.161f, 0.98f);
    c[ImGuiCol_Border]               = ImVec4(0.200f, 0.224f, 0.275f, 1.00f);
    c[ImGuiCol_FrameBg]              = ImVec4(0.133f, 0.149f, 0.180f, 1.00f);
    c[ImGuiCol_FrameBgHovered]       = ImVec4(0.180f, 0.200f, 0.243f, 1.00f);
    c[ImGuiCol_FrameBgActive]        = ImVec4(0.216f, 0.243f, 0.298f, 1.00f);
    c[ImGuiCol_TitleBg]              = ImVec4(0.090f, 0.098f, 0.118f, 1.00f);
    c[ImGuiCol_TitleBgActive]        = ImVec4(0.122f, 0.133f, 0.161f, 1.00f);
    c[ImGuiCol_Header]               = ImVec4(0.153f, 0.173f, 0.212f, 1.00f);
    c[ImGuiCol_HeaderHovered]        = ImVec4(0.200f, 0.227f, 0.278f, 1.00f);
    c[ImGuiCol_HeaderActive]         = ImVec4(0.231f, 0.510f, 0.965f, 0.55f); // #3B82F6
    c[ImGuiCol_Button]               = ImVec4(0.165f, 0.180f, 0.220f, 1.00f); // #2A2E38
    c[ImGuiCol_ButtonHovered]        = ImVec4(0.208f, 0.231f, 0.282f, 1.00f); // #353B48
    c[ImGuiCol_ButtonActive]         = ImVec4(0.231f, 0.510f, 0.965f, 0.90f);
    c[ImGuiCol_SliderGrab]           = ImVec4(0.376f, 0.647f, 0.980f, 0.85f);
    c[ImGuiCol_SliderGrabActive]     = ImVec4(0.231f, 0.510f, 0.965f, 1.00f);
    c[ImGuiCol_CheckMark]            = ImVec4(0.231f, 0.510f, 0.965f, 1.00f);
    c[ImGuiCol_PlotHistogram]        = ImVec4(0.231f, 0.510f, 0.965f, 0.85f);
    c[ImGuiCol_Text]                 = ImVec4(0.898f, 0.906f, 0.922f, 1.00f); // #E5E7EB
    c[ImGuiCol_TextDisabled]         = ImVec4(0.545f, 0.580f, 0.647f, 1.00f); // #8B94A5
    c[ImGuiCol_Separator]            = ImVec4(0.200f, 0.224f, 0.275f, 1.00f);
}

SidebarActions SidebarUI::draw(unsigned winW,
                               unsigned winH,
                               World& world,
                               Simulation& sim,
                               InputHandler& input,
                               const FrameStats& frameStats) {
    SidebarActions actions;
    const float width = std::min(SIDEBAR_WIDTH, static_cast<float>(winW) * 0.5f);
    const float posX = static_cast<float>(winW) - width;

    ImGui::SetNextWindowPos(ImVec2(posX, 0.f), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(width, static_cast<float>(winH)), ImGuiCond_Always);
    constexpr ImGuiWindowFlags flags =
        ImGuiWindowFlags_NoTitleBar |
        ImGuiWindowFlags_NoResize |
        ImGuiWindowFlags_NoMove |
        ImGuiWindowFlags_NoCollapse;

    ImGui::Begin("MAPF Sidebar", nullptr, flags);

    // ------------------------------------------------------------------------
    // 1. Simulation
    // ------------------------------------------------------------------------
    if (ImGui::CollapsingHeader("Simulation", ImGuiTreeNodeFlags_DefaultOpen)) {
        const bool running = sim.isRunning();
        const float halfW = (ImGui::GetContentRegionAvail().x - 8.f) * 0.5f;

        if (running) {
            ImGui::PushStyleColor(ImGuiCol_Button,        ImVec4(0.68f, 0.45f, 0.10f, 1.f));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.78f, 0.53f, 0.14f, 1.f));
            ImGui::PushStyleColor(ImGuiCol_ButtonActive,  ImVec4(0.58f, 0.38f, 0.08f, 1.f));
            if (ImGui::Button("Pause (Espace)", ImVec2(halfW, 30.f))) {
                sim.setRunning(false);
            }
            ImGui::PopStyleColor(3);
        } else {
            ImGui::PushStyleColor(ImGuiCol_Button,        ImVec4(0.11f, 0.48f, 0.35f, 1.f));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.14f, 0.58f, 0.42f, 1.f));
            ImGui::PushStyleColor(ImGuiCol_ButtonActive,  ImVec4(0.09f, 0.40f, 0.29f, 1.f));
            if (ImGui::Button("Lecture (Espace)", ImVec2(halfW, 30.f))) {
                sim.setRunning(true);
            }
            ImGui::PopStyleColor(3);
        }

        ImGui::SameLine();
        ImGui::BeginDisabled(running);
        if (ImGui::Button("Pas suivant", ImVec2(halfW, 30.f))) {
            sim.step();
        }
        ImGui::EndDisabled();

        const float thirdW = (ImGui::GetContentRegionAvail().x - 16.f) / 3.f;
        if (ImGui::Button("Reset", ImVec2(thirdW, 0.f))) {
            sim.reset();
        }
        ImGui::SameLine();
        if (ImGui::Button("Recalculer", ImVec2(thirdW, 0.f))) {
            sim.forceFullReplan();
        }
        ImGui::SameLine();
        if (ImGui::Button("Effacer", ImVec2(thirdW, 0.f))) {
            world.clear();
            sim.invalidatePlans();
            sim.clearItineraries();
            sim.resetStats();
            input.setSelectedRobot(ANY_ROBOT);
        }

        float stepsPerSec = (sim.secondsPerStep() > 0.0)
            ? static_cast<float>(1.0 / sim.secondsPerStep())
            : 3.3f;
        ImGui::SetNextItemWidth(-1.f);
        if (ImGui::SliderFloat("##speed", &stepsPerSec, 1.0f, 20.0f, "Vitesse : %.1f pas/s")) {
            sim.setSecondsPerStep(1.0 / static_cast<double>(stepsPerSec));
        }

        if (ImGui::Button("Recentrer la vue", ImVec2(-1.f, 0.f))) {
            actions.fitView = true;
        }

        int doneGoals = 0;
        for (const Goal& g : world.goals()) {
            if (g.done) ++doneGoals;
        }
        std::size_t makespan = 0;
        for (const Path& p : sim.plans()) {
            if (p.size() > 1) makespan = std::max(makespan, p.size() - 1);
        }
        ImGui::TextDisabled("Temps %d / %zu  |  %zu robots  |  %d / %zu obj.",
                            sim.currentTime(), makespan, world.robots().size(),
                            doneGoals, world.goals().size());
    }

    // ------------------------------------------------------------------------
    // 2. Outils d'édition
    // ------------------------------------------------------------------------
    if (ImGui::CollapsingHeader("Outils", ImGuiTreeNodeFlags_DefaultOpen)) {
        const float halfW = (ImGui::GetContentRegionAvail().x - 8.f) * 0.5f;
        auto toolButton = [&](const char* label, EditMode m) {
            const bool active = (input.mode() == m);
            if (active) {
                ImGui::PushStyleColor(ImGuiCol_Button,        ImVec4(0.231f, 0.510f, 0.965f, 1.f));
                ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.290f, 0.565f, 0.980f, 1.f));
                ImGui::PushStyleColor(ImGuiCol_ButtonActive,  ImVec4(0.180f, 0.440f, 0.880f, 1.f));
                ImGui::PushStyleColor(ImGuiCol_Text,          ImVec4(0.98f, 0.99f, 1.00f, 1.f));
            }
            if (ImGui::Button(label, ImVec2(halfW, 28.f))) {
                input.setMode(m);
            }
            if (active) ImGui::PopStyleColor(4);
        };

        toolButton("[1] Mur",       EditMode::Wall);
        ImGui::SameLine();
        toolButton("[2] Robot",     EditMode::Robot);
        toolButton("[3] Objectif",  EditMode::SharedGoal);
        ImGui::SameLine();
        toolButton("[4] Dédié",     EditMode::DedicatedGoal);

        if (input.mode() == EditMode::DedicatedGoal) {
            if (world.robots().empty()) {
                ImGui::TextDisabled("Place d'abord un robot sur la grille.");
            } else {
                ImGui::Text("Robot cible :");
                for (std::size_t i = 0; i < world.robots().size(); ++i) {
                    const RobotId rid = world.robots()[i].id;
                    const sf::Color rc = Renderer::robotColor(rid);
                    const bool isSel = (input.selectedRobot() == rid);
                    ImGui::PushID(rid);
                    ImGui::PushStyleColor(ImGuiCol_Button,
                        ImVec4(rc.r / 255.f, rc.g / 255.f, rc.b / 255.f, isSel ? 1.0f : 0.30f));
                    ImGui::PushStyleColor(ImGuiCol_Text,
                        isSel ? ImVec4(0.05f, 0.07f, 0.11f, 1.f) : ImVec4(0.92f, 0.94f, 0.98f, 1.f));
                    char rbuf[16];
                    std::snprintf(rbuf, sizeof(rbuf), "R%d", rid);
                    if (ImGui::Button(rbuf, ImVec2(42.f, 0.f))) {
                        input.setSelectedRobot(rid);
                    }
                    ImGui::PopStyleColor(2);
                    ImGui::PopID();
                    if (i + 1 < world.robots().size() && (i % 6) != 5) {
                        ImGui::SameLine();
                    }
                }
            }
        }
        ImGui::TextDisabled("G: placer  |  D: effacer  |  Molette: zoom  |  Milieu: bouger");
    }

    // ------------------------------------------------------------------------
    // 3. Scènes & Presets (presets/)
    // ------------------------------------------------------------------------
    if (ImGui::CollapsingHeader("Scènes", ImGuiTreeNodeFlags_DefaultOpen)) {
        if (ImGui::BeginChild("PresetList", ImVec2(-1.f, 145.f), true)) {
            for (int i = 0; i < static_cast<int>(presets_.size()); ++i) {
                const PresetInfo& p = presets_[static_cast<std::size_t>(i)];
                char label[256];
                std::snprintf(label, sizeof(label), "%s  (%dx%d, %dR / %d obj)##p%d",
                              p.name.c_str(), p.width, p.height, p.robots, p.goals, i);
                if (ImGui::Selectable(label, selectedPresetIdx_ == i)) {
                    std::string loadedName;
                    if (loadScene(world, p.path, &loadedName)) {
                        selectedPresetIdx_ = i;
                        actions.worldReplaced = true;
                        statusBanner_ = "Chargé : " + loadedName;
                    } else {
                        statusBanner_ = "Erreur de chargement";
                    }
                }
            }
            if (presets_.empty()) {
                ImGui::TextDisabled("Aucune scène .mapf");
            }
        }
        ImGui::EndChild();

        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x - 146.f);
        ImGui::InputText("##save_name", saveNameBuf_, sizeof(saveNameBuf_));
        ImGui::SameLine();
        if (ImGui::Button("Sauver", ImVec2(64.f, 0.f))) {
            const std::string file = presetsDir_ + "/" + sanitizePresetFilename(saveNameBuf_);
            if (saveScene(world, file, saveNameBuf_)) {
                refreshPresets();
                for (int i = 0; i < static_cast<int>(presets_.size()); ++i) {
                    if (presets_[static_cast<std::size_t>(i)].path == file) {
                        selectedPresetIdx_ = i;
                        break;
                    }
                }
                statusBanner_ = "Enregistré : " + sanitizePresetFilename(saveNameBuf_);
            } else {
                statusBanner_ = "Échec de l'enregistrement";
            }
        }
        ImGui::SameLine();
        if (ImGui::Button("Actual.", ImVec2(74.f, 0.f))) {
            refreshPresets();
            statusBanner_ = "Liste actualisée";
        }
        if (!statusBanner_.empty()) {
            ImGui::TextDisabled("%s", statusBanner_.c_str());
        }
    }

    // ------------------------------------------------------------------------
    // 4. Générateur de cartes
    // ------------------------------------------------------------------------
    if (ImGui::CollapsingHeader("Générateur")) {
        const char* styles[] = { "Aléatoire", "Entrepôt", "Labyrinthe", "Salles" };
        int styleIdx = static_cast<int>(genParams_.style);
        ImGui::SetNextItemWidth(-1.f);
        if (ImGui::Combo("##style", &styleIdx, styles, 4)) {
            genParams_.style = static_cast<MapStyle>(styleIdx);
        }

        ImGui::SetNextItemWidth(-1.f);
        ImGui::SliderInt("##genW", &genParams_.width, 8, 100, "Largeur : %d");
        ImGui::SetNextItemWidth(-1.f);
        ImGui::SliderInt("##genH", &genParams_.height, 8, 70, "Hauteur : %d");
        ImGui::SetNextItemWidth(-1.f);
        ImGui::SliderInt("##genWall", &genParams_.wallPercent, 0, 45, "Murs : %d%%");
        ImGui::SetNextItemWidth(-1.f);
        ImGui::SliderInt("##genR", &genParams_.robotCount, 0, 24, "Robots : %d");
        ImGui::SetNextItemWidth(-1.f);
        ImGui::SliderInt("##genG", &genParams_.goalCount, 0, 200, "Objectifs : %d");

        int seedInt = static_cast<int>(genParams_.seed);
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x - 74.f);
        if (ImGui::InputInt("##seed", &seedInt)) {
            genParams_.seed = static_cast<std::uint32_t>(std::max(0, seedInt));
        }
        ImGui::SameLine();
        if (ImGui::Button("Aléa", ImVec2(66.f, 0.f))) {
            static std::mt19937 seedRng{std::random_device{}()};
            genParams_.seed = seedRng() % 100000;
        }

        ImGui::PushStyleColor(ImGuiCol_Button,        ImVec4(0.231f, 0.510f, 0.965f, 0.85f));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.290f, 0.565f, 0.980f, 1.f));
        if (ImGui::Button("Générer la carte", ImVec2(-1.f, 28.f))) {
            generateMap(world, genParams_);
            selectedPresetIdx_ = -1;
            actions.worldReplaced = true;
            statusBanner_ = "Nouvelle carte générée";
        }
        ImGui::PopStyleColor(2);
    }

    // ------------------------------------------------------------------------
    // 5. Performances
    // ------------------------------------------------------------------------
    if (ImGui::CollapsingHeader("Performances", ImGuiTreeNodeFlags_DefaultOpen)) {
        ImGui::Text("%.0f FPS  |  Rendu %.2f ms", frameStats.fps, frameStats.render.emaMs);

        const ReplanStats& rs = sim.replanStats();
        if (rs.total.count == 0) {
            ImGui::TextDisabled("Aucun calcul effectué");
        } else {
            ImVec4 col(0.25f, 0.80f, 0.55f, 1.f);
            if (rs.total.lastMs > 16.0)      col = ImVec4(0.94f, 0.42f, 0.48f, 1.f);
            else if (rs.total.lastMs >= 8.0) col = ImVec4(0.95f, 0.72f, 0.22f, 1.f);

            ImGui::TextColored(col, "Dernier calcul : %.2f ms (moy %.2f)",
                               rs.total.lastMs, rs.total.emaMs);
            ImGui::TextDisabled("Distances %.2f  |  Assign. %.2f  |  Chemins %.2f ms",
                                rs.cache.lastMs, rs.assign.lastMs, rs.plan.lastMs);
        }

        const OrchestratorStatus& os = sim.orchestratorStatus();
        const char* lvl = "En attente";
        switch (os.lastLevel) {
            case ReplanLevel::None:           lvl = "En attente"; break;
            case ReplanLevel::LocalRepair:    lvl = "Locale";     break;
            case ReplanLevel::ReplanPaths:    lvl = "Chemins";    break;
            case ReplanLevel::FullReoptimize: lvl = "Complète";   break;
        }
        if (os.driftRatio > 0.005) {
            ImGui::TextDisabled("Màj : %s  |  Écart : %.0f %%", lvl, os.driftRatio * 100.0);
        } else {
            ImGui::TextDisabled("Màj : %s", lvl);
        }

        if (ImGui::TreeNode("Réglages orchestrateur")) {
            OrchestratorConfig& cfg = sim.orchestratorConfig();
            int debounceMs = static_cast<int>(std::round(cfg.debounceSec * 1000.0));
            ImGui::SetNextItemWidth(-1.f);
            if (ImGui::SliderInt("##debounce", &debounceMs, 0, 500, "Délai drag : %d ms")) {
                cfg.debounceSec = static_cast<double>(debounceMs) / 1000.0;
            }
            int maxDriftPct = static_cast<int>(std::round(cfg.maxDriftRatio * 100.0));
            ImGui::SetNextItemWidth(-1.f);
            if (ImGui::SliderInt("##maxdrift", &maxDriftPct, 5, 50, "Seuil ré-opti : %d%%")) {
                cfg.maxDriftRatio = static_cast<double>(maxDriftPct) / 100.0;
            }
            ImGui::TextDisabled("Compteurs — L:%zu  C:%zu  G:%zu  |  En retard: %zu",
                                os.level1Count, os.level2Count, os.level3Count, os.staleGoals);
            ImGui::TreePop();
        }
    }

    ImGui::End();
    return actions;
}

}  // namespace mapf
