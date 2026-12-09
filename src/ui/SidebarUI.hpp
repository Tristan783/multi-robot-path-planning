#pragma once
#include <string>
#include <vector>
#include "core/MapGenerator.hpp"
#include "core/SceneIO.hpp"
#include "core/World.hpp"
#include "sim/Profiler.hpp"
#include "sim/Simulation.hpp"
#include "ui/InputHandler.hpp"

namespace mapf {

struct SidebarActions {
    bool fitView          = false;
    bool toggleFullscreen = false;
    bool worldReplaced    = false;
};

class SidebarUI {
public:
    static constexpr float SIDEBAR_WIDTH = 340.f;

    void init();
    void applyDarkTheme();
    void refreshPresets();

    SidebarActions draw(unsigned winW,
                        unsigned winH,
                        World& world,
                        Simulation& sim,
                        InputHandler& input,
                        const FrameStats& frameStats);

private:
    std::string presetsDir_;
    std::vector<PresetInfo> presets_;
    int selectedPresetIdx_ = -1;
    char saveNameBuf_[128] = "my_scene";
    std::string statusBanner_;
    GeneratorParams genParams_;
};

}  // namespace mapf
