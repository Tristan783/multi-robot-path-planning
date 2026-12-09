# ============================================================================
# CMakeLists.txt : décrit comment compiler le projet.
# Build :   cmake -S . -B build && cmake --build build -j
# Run   :   ./build/mapf
# ============================================================================
cmake_minimum_required(VERSION 3.16)
project(mapf LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(BUILD_SHARED_LIBS OFF)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

include(FetchContent)
set(FETCHCONTENT_UPDATES_DISCONNECTED ON)
set(SFML_BUILD_AUDIO OFF CACHE BOOL "" FORCE)
set(SFML_BUILD_NETWORK OFF CACHE BOOL "" FORCE)
FetchContent_Declare(SFML
    GIT_REPOSITORY https://github.com/SFML/SFML.git
    GIT_TAG 2.6.1)
FetchContent_MakeAvailable(SFML)

FetchContent_Declare(imgui
    GIT_REPOSITORY https://github.com/ocornut/imgui.git
    GIT_TAG v1.90.9
    GIT_SHALLOW ON)
FetchContent_MakeAvailable(imgui)
FetchContent_GetProperties(imgui SOURCE_DIR IMGUI_DIR)

set(IMGUI_SFML_FIND_SFML OFF CACHE BOOL "" FORCE)
set(IMGUI_SFML_IMGUI_DEMO OFF CACHE BOOL "" FORCE)
FetchContent_Declare(ImGui-SFML
    GIT_REPOSITORY https://github.com/SFML/imgui-sfml.git
    GIT_TAG v2.6.1
    GIT_SHALLOW ON)
FetchContent_MakeAvailable(ImGui-SFML)

# Tous les .cpp de src/ sont compilés automatiquement (relance cmake si tu en ajoutes).
file(GLOB_RECURSE SRC_FILES CONFIGURE_DEPENDS src/*.cpp)
add_executable(mapf ${SRC_FILES})
target_include_directories(mapf PRIVATE src)   # -> #include "core/Grid.hpp"
target_compile_options(mapf PRIVATE -Wall -Wextra)
target_link_libraries(mapf PRIVATE sfml-graphics sfml-window sfml-system ImGui-SFML::ImGui-SFML)

add_executable(mapf_bench
    tests/bench_pipeline.cpp
    src/core/Grid.cpp
    src/core/World.cpp
    src/core/DistanceCache.cpp
    src/core/MapGenerator.cpp
    src/core/SceneIO.cpp
    src/planning/AStar.cpp
    src/planning/GoalAssigner.cpp
    src/planning/PrioritizedPlanner.cpp
    src/planning/ReservationTable.cpp
    src/sim/PlanOrchestrator.cpp
    src/sim/Simulation.cpp
)
target_include_directories(mapf_bench PRIVATE src)
target_compile_options(mapf_bench PRIVATE -Wall -Wextra)
