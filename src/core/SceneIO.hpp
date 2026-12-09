#pragma once
#include <string>
#include <vector>
#include "core/World.hpp"

namespace mapf {

struct PresetInfo {
    std::string name;
    std::string path;
    int width  = 0;
    int height = 0;
    int robots = 0;
    int goals  = 0;
};

std::string resolvePresetsDir();
std::string sanitizePresetFilename(const std::string& name);

bool saveScene(const World& world,
               const std::string& path,
               const std::string& displayName);

bool loadScene(World& world,
               const std::string& path,
               std::string* outName = nullptr);

std::vector<PresetInfo> listPresets(const std::string& dir);
void ensureDefaultPresets(const std::string& dir);

}  // namespace mapf
