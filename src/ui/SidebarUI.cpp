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

void SidebarUI::applyDarkTheme() {
    ImGuiStyle& style = ImGui::GetStyle();
    style.WindowRounding    = 0.f;
    style.ChildRounding     = 5.f;
    style.FrameRounding     = 4.f;
    style.GrabRounding      = 4.f;
    style.ScrollbarRounding = 4.f;
    style.WindowPadding     = ImVec2(12.f, 10.f);
    style.FramePadding      = ImVec2(8.f, 5.f);
    style.ItemSpacing       = ImVec2(8.f, 6.f);
    style.ScrollbarSize     = 11.f;

    ImVec4* c = style.Colors;
    c[ImGuiCol_WindowBg]             = ImVec4(0.055f, 0.071f, 0.106f, 1.00f);
    c[ImGuiCol_ChildBg]              = ImVec4(0.078f, 0.102f, 0.153f, 1.00f);
    c[ImGuiCol_PopupBg]              = ImVec4(0.078f, 0.102f, 0.153f, 0.98f);
    c[ImGuiCol_Border]               = ImVec4(0.165f, 0.216f, 0.322f, 1.00f);
    c[ImGuiCol_FrameBg]              = ImVec4(0.106f, 0.137f, 0.204f, 1.00f);
    c[ImGuiCol_FrameBgHovered]       = ImVec4(0.145f, 0.192f, 0.286f, 1.00f);
    c[ImGuiCol_FrameBgActive]        = ImVec4(0.180f, 0.243f, 0.361f, 1.00f);
    c[ImGuiCol_TitleBg]              = ImVec4(0.055f, 0.071f, 0.106f, 1.00f);
    c[ImGuiCol_TitleBgActive]        = ImVec4(0.078f, 0.102f, 0.153f, 1.00f);
    c[ImGuiCol_Header]               = ImVec4(0.125f, 0.165f, 0.247f, 1.00f);
    c[ImGuiCol_HeaderHovered]        = ImVec4(0.169f, 0.231f, 0.345f, 1.00f);
    c[ImGuiCol_HeaderActive]         = ImVec4(0.133f, 0.520f, 0.650f, 0.80f);
    c[ImGuiCol_Button]               = ImVec4(0.129f, 0.173f, 0.259f, 1.00f);
    c[ImGuiCol_ButtonHovered]        = ImVec4(0.184f, 0.247f, 0.369f, 1.00f);
    c[ImGuiCol_ButtonActive]         = ImVec4(0.133f, 0.520f, 0.650f, 1.00f);
    c[ImGuiCol_SliderGrab]           = ImVec4(0.133f, 0.827f, 0.933f, 0.85f);
    c[ImGuiCol_SliderGrabActive]     = ImVec4(0.220f, 0.890f, 0.980f, 1.00f);
    c[ImGuiCol_CheckMark]            = ImVec4(0.133f, 0.827f, 0.933f, 1.00f);
    c[ImGuiCol_PlotHistogram]        = ImVec4(0.133f, 0.827f, 0.933f, 0.90f);
    c[ImGuiCol_Text]                 = ImVec4(0.890f, 0.918f, 0.957f, 1.00f);
    c[ImGuiCol_TextDisabled]         = ImVec4(0.545f, 0.608f, 0.706f, 1.00f);
    c[ImGuiCol_Separator]            = ImVec4(0.165f, 0.216f, 0.322f, 1.00f);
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

    ImGui::Begin("MAPF Lab Sidebar", nullptr, flags);

    // ------------------------------------------------------------------------
    // 1. Simulation Controls
    // ------------------------------------------------------------------------
    if (ImGui::CollapsingHeader("Simulation", ImGuiTreeNodeFlags_DefaultOpen)) {
        const bool running = sim.isRunning();
        const float halfW = (ImGui::GetContentRegionAvail().x - 8.f) * 0.5f;

        if (running) {
            ImGui::PushStyleColor(ImGuiCol_Button,        ImVec4(0.76f, 0.50f, 0.08f, 1.f));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.88f, 0.58f, 0.12f, 1.f));
            ImGui::PushStyleColor(ImGuiCol_ButtonActive,  ImVec4(0.65f, 0.42f, 0.06f, 1.f));
            if (ImGui::Button("PAUSE (Space)", ImVec2(halfW, 28.f))) {
                sim.setRunning(false);
            }
            ImGui::PopStyleColor(3);
        } else {
            ImGui::PushStyleColor(ImGuiCol_Button,        ImVec4(0.08f, 0.55f, 0.42f, 1.f));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.11f, 0.68f, 0.52f, 1.f));
            ImGui::PushStyleColor(ImGuiCol_ButtonActive,  ImVec4(0.06f, 0.45f, 0.34f, 1.f));
            if (ImGui::Button("PLAY (Space)", ImVec2(halfW, 28.f))) {
                sim.setRunning(true);
            }
            ImGui::PopStyleColor(3);
        }

        ImGui::SameLine();
        ImGui::BeginDisabled(running);
        if (ImGui::Button("Step", ImVec2(halfW, 28.f))) {
            sim.step();
        }
        ImGui::EndDisabled();

        const float thirdW = (ImGui::GetContentRegionAvail().x - 16.f) / 3.f;
        if (ImGui::Button("Reset", ImVec2(thirdW, 0.f))) {
            sim.reset();
        }
        ImGui::SameLine();
        if (ImGui::Button("Replan (R)", ImVec2(thirdW, 0.f))) {
            sim.forceFullReplan();
        }
        ImGui::SameLine();
        if (ImGui::Button("Clear (C)", ImVec2(thirdW, 0.f))) {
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
        if (ImGui::SliderFloat("##speed", &stepsPerSec, 1.0f, 20.0f, "Speed: %.1f steps/s")) {
            sim.setSecondsPerStep(1.0 / static_cast<double>(stepsPerSec));
        }

        if (ImGui::Button("Fit View", ImVec2(halfW, 0.f))) {
            actions.fitView = true;
        }
        ImGui::SameLine();
        if (ImGui::Button("Fullscreen (F11)", ImVec2(halfW, 0.f))) {
            actions.toggleFullscreen = true;
        }

        int doneGoals = 0;
        for (const Goal& g : world.goals()) {
            if (g.done) ++doneGoals;
        }
        std::size_t makespan = 0;
        for (const Path& p : sim.plans()) {
            if (p.size() > 1) makespan = std::max(makespan, p.size() - 1);
        }
        ImGui::TextDisabled("t = %d / %zu   |   Robots: %zu   |   Goals: %d / %zu",
                            sim.currentTime(), makespan, world.robots().size(),
                            doneGoals, world.goals().size());
    }

    // ------------------------------------------------------------------------
    // 2. Edit Tools
    // ------------------------------------------------------------------------
    if (ImGui::CollapsingHeader("Edit Tools", ImGuiTreeNodeFlags_DefaultOpen)) {
        const float halfW = (ImGui::GetContentRegionAvail().x - 8.f) * 0.5f;
        auto toolButton = [&](const char* label, EditMode m, const ImVec4& accent) {
            const bool active = (input.mode() == m);
            if (active) {
                ImGui::PushStyleColor(ImGuiCol_Button,        accent);
                ImGui::PushStyleColor(ImGuiCol_ButtonHovered, accent);
                ImGui::PushStyleColor(ImGuiCol_ButtonActive,  accent);
                ImGui::PushStyleColor(ImGuiCol_Text,          ImVec4(0.05f, 0.07f, 0.11f, 1.f));
            }
            if (ImGui::Button(label, ImVec2(halfW, 26.f))) {
                input.setMode(m);
            }
            if (active) ImGui::PopStyleColor(4);
        };

        toolButton("[1] Wall",      EditMode::Wall,          ImVec4(0.58f, 0.64f, 0.72f, 1.f));
        ImGui::SameLine();
        toolButton("[2] Robot",     EditMode::Robot,         ImVec4(0.22f, 0.74f, 0.97f, 1.f));
        toolButton("[3] Shared",    EditMode::SharedGoal,    ImVec4(0.98f, 0.75f, 0.14f, 1.f));
        ImGui::SameLine();
        toolButton("[4] Dedicated", EditMode::DedicatedGoal, ImVec4(0.96f, 0.45f, 0.71f, 1.f));

        if (input.mode() == EditMode::DedicatedGoal) {
            if (world.robots().empty()) {
                ImGui::TextDisabled("Place a robot first.");
            } else {
                ImGui::Text("Owner robot:");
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
                    if (ImGui::Button(rbuf, ImVec2(38.f, 0.f))) {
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
        ImGui::TextDisabled("L: Place  R: Erase  Wheel: Zoom  Mid: Pan");
    }

    // ------------------------------------------------------------------------
    // 3. Unified Presets (presets/)
    // ------------------------------------------------------------------------
    if (ImGui::CollapsingHeader("Presets (presets/)", ImGuiTreeNodeFlags_DefaultOpen)) {
        if (ImGui::BeginChild("PresetList", ImVec2(-1.f, 130.f), true)) {
            for (int i = 0; i < static_cast<int>(presets_.size()); ++i) {
                const PresetInfo& p = presets_[static_cast<std::size_t>(i)];
                char label[256];
                std::snprintf(label, sizeof(label), "%s  (%dx%d | %dR %dG)##p%d",
                              p.name.c_str(), p.width, p.height, p.robots, p.goals, i);
                if (ImGui::Selectable(label, selectedPresetIdx_ == i)) {
                    std::string loadedName;
                    if (loadScene(world, p.path, &loadedName)) {
                        selectedPresetIdx_ = i;
                        actions.worldReplaced = true;
                        statusBanner_ = "Loaded: " + loadedName;
                    } else {
                        statusBanner_ = "Failed to load preset";
                    }
                }
            }
            if (presets_.empty()) {
                ImGui::TextDisabled("No .mapf presets found");
            }
        }
        ImGui::EndChild();

        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x - 118.f);
        ImGui::InputText("##save_name", saveNameBuf_, sizeof(saveNameBuf_));
        ImGui::SameLine();
        if (ImGui::Button("Save", ImVec2(52.f, 0.f))) {
            const std::string file = presetsDir_ + "/" + sanitizePresetFilename(saveNameBuf_);
            if (saveScene(world, file, saveNameBuf_)) {
                refreshPresets();
                for (int i = 0; i < static_cast<int>(presets_.size()); ++i) {
                    if (presets_[static_cast<std::size_t>(i)].path == file) {
                        selectedPresetIdx_ = i;
                        break;
                    }
                }
                statusBanner_ = std::string("Saved ") + sanitizePresetFilename(saveNameBuf_);
            } else {
                statusBanner_ = "Save failed";
            }
        }
        ImGui::SameLine();
        if (ImGui::Button("Refresh", ImVec2(58.f, 0.f))) {
            refreshPresets();
            statusBanner_ = "Presets refreshed";
        }
        if (!statusBanner_.empty()) {
            ImGui::TextDisabled("%s", statusBanner_.c_str());
        }
    }

    // ------------------------------------------------------------------------
    // 4. Map Generator
    // ------------------------------------------------------------------------
    if (ImGui::CollapsingHeader("Map Generator")) {
        const char* styles[] = { "Random Obstacles", "Warehouse", "Maze", "Rooms" };
        int styleIdx = static_cast<int>(genParams_.style);
        ImGui::SetNextItemWidth(-1.f);
        if (ImGui::Combo("##style", &styleIdx, styles, 4)) {
            genParams_.style = static_cast<MapStyle>(styleIdx);
        }

        ImGui::SetNextItemWidth(-1.f);
        ImGui::SliderInt("##genW", &genParams_.width, 8, 100, "Width: %d");
        ImGui::SetNextItemWidth(-1.f);
        ImGui::SliderInt("##genH", &genParams_.height, 8, 70, "Height: %d");
        ImGui::SetNextItemWidth(-1.f);
        ImGui::SliderInt("##genWall", &genParams_.wallPercent, 0, 45, "Walls: %d%%");
        ImGui::SetNextItemWidth(-1.f);
        ImGui::SliderInt("##genR", &genParams_.robotCount, 0, 24, "Robots: %d");
        ImGui::SetNextItemWidth(-1.f);
        ImGui::SliderInt("##genG", &genParams_.goalCount, 0, 200, "Goals: %d");

        int seedInt = static_cast<int>(genParams_.seed);
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x - 66.f);
        if (ImGui::InputInt("##seed", &seedInt)) {
            genParams_.seed = static_cast<std::uint32_t>(std::max(0, seedInt));
        }
        ImGui::SameLine();
        if (ImGui::Button("Rnd", ImVec2(58.f, 0.f))) {
            static std::mt19937 seedRng{std::random_device{}()};
            genParams_.seed = seedRng() % 100000;
        }

        ImGui::PushStyleColor(ImGuiCol_Button,        ImVec4(0.14f, 0.45f, 0.68f, 1.f));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.18f, 0.56f, 0.82f, 1.f));
        if (ImGui::Button("Generate Map", ImVec2(-1.f, 26.f))) {
            generateMap(world, genParams_);
            selectedPresetIdx_ = -1;
            actions.worldReplaced = true;
            statusBanner_ = "Generated new map";
        }
        ImGui::PopStyleColor(2);
    }

    // ------------------------------------------------------------------------
    // 5. Live Profiler & Orchestrator
    // ------------------------------------------------------------------------
    if (ImGui::CollapsingHeader("Profiler & Orchestrator", ImGuiTreeNodeFlags_DefaultOpen)) {
        ImGui::Text("FPS: %.0f   |   Frame: %.2f ms   |   Render: %.2f ms",
                    frameStats.fps, frameStats.frame.emaMs, frameStats.render.emaMs);

        const ReplanStats& rs = sim.replanStats();
        if (rs.total.count == 0) {
            ImGui::TextDisabled("Replans: 0");
        } else {
            ImVec4 col(0.20f, 0.83f, 0.60f, 1.f);
            if (rs.total.lastMs > 16.0)      col = ImVec4(0.98f, 0.44f, 0.52f, 1.f);
            else if (rs.total.lastMs >= 8.0) col = ImVec4(0.98f, 0.75f, 0.14f, 1.f);

            ImGui::TextColored(col, "Replan #%zu: %.2f ms (avg %.2f, max %.2f)",
                               rs.total.count, rs.total.lastMs, rs.total.emaMs, rs.total.maxMs);
            ImGui::Text("Cache: %.2f  |  Assign: %.2f  |  Plan: %.2f ms",
                        rs.cache.lastMs, rs.assign.lastMs, rs.plan.lastMs);

            const char* dom = "Cache";
            double domMs = rs.cache.emaMs;
            if (rs.assign.emaMs > domMs) { dom = "Assign"; domMs = rs.assign.emaMs; }
            if (rs.plan.emaMs > domMs)   { dom = "Plan";   domMs = rs.plan.emaMs; }
            const int pct = (rs.total.emaMs > 0.0)
                ? std::min(100, static_cast<int>(std::round(100.0 * domMs / rs.total.emaMs)))
                : 0;
            ImGui::TextDisabled("Bottleneck: %s (%d%%)", dom, pct);
        }

        const OrchestratorStatus& os = sim.orchestratorStatus();
        const char* lvl = "L0 (Idle)";
        switch (os.lastLevel) {
            case ReplanLevel::None:           lvl = "L0 (Idle)";         break;
            case ReplanLevel::LocalRepair:    lvl = "L1 (Local Repair)"; break;
            case ReplanLevel::ReplanPaths:    lvl = "L2 (Replan Paths)"; break;
            case ReplanLevel::FullReoptimize: lvl = "L3 (Full Reopt)";   break;
        }
        ImGui::Separator();
        ImGui::Text("Orch: %s", lvl);
        ImGui::TextDisabled("Counts L1:%zu  L2:%zu  L3:%zu  |  Stale: %zu",
                            os.level1Count, os.level2Count, os.level3Count, os.staleGoals);

        OrchestratorConfig& cfg = sim.orchestratorConfig();
        const float ratio = (cfg.maxDriftRatio > 0.0)
            ? static_cast<float>(std::clamp(os.driftRatio / cfg.maxDriftRatio, 0.0, 1.0))
            : 0.f;
        char driftBuf[48];
        std::snprintf(driftBuf, sizeof(driftBuf), "Drift: %.0f%% / %.0f%%",
                      os.driftRatio * 100.0, cfg.maxDriftRatio * 100.0);
        ImGui::ProgressBar(ratio, ImVec2(-1.f, 16.f), driftBuf);

        int debounceMs = static_cast<int>(std::round(cfg.debounceSec * 1000.0));
        ImGui::SetNextItemWidth(-1.f);
        if (ImGui::SliderInt("##debounce", &debounceMs, 0, 500, "Debounce: %d ms")) {
            cfg.debounceSec = static_cast<double>(debounceMs) / 1000.0;
        }
        int maxDriftPct = static_cast<int>(std::round(cfg.maxDriftRatio * 100.0));
        ImGui::SetNextItemWidth(-1.f);
        if (ImGui::SliderInt("##maxdrift", &maxDriftPct, 5, 50, "Max Drift: %d%%")) {
            cfg.maxDriftRatio = static_cast<double>(maxDriftPct) / 100.0;
        }
    }

    ImGui::End();
    return actions;
}

}  // namespace mapf
