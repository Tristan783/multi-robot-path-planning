# ============================================================================
# CMakeLists.txt : décrit comment compiler le projet.
# Build :   cmake -S . -B build && cmake --build build -j
# Run   :   ./build/mapf
# SFML est téléchargée et compilée automatiquement (FetchContent) : il faut
# juste avoir git + un compilateur C++17 + CMake >= 3.16.
# Sous Linux, SFML a besoin de libs système (X11, OpenGL, freetype...). Si le
# configure se plaint : sudo apt install libx11-dev libxrandr-dev libudev-dev
#   libgl1-mesa-dev libfreetype6-dev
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
set(SFML_BUILD_AUDIO OFF CACHE BOOL "" FORCE)
set(SFML_BUILD_NETWORK OFF CACHE BOOL "" FORCE)
FetchContent_Declare(SFML
    GIT_REPOSITORY https://github.com/SFML/SFML.git
    GIT_TAG 2.6.1)
FetchContent_MakeAvailable(SFML)

# Tous les .cpp de src/ sont compilés automatiquement (relance cmake si tu en ajoutes).
file(GLOB_RECURSE SRC_FILES CONFIGURE_DEPENDS src/*.cpp)
add_executable(mapf ${SRC_FILES})
target_include_directories(mapf PRIVATE src)   # -> #include "core/Grid.hpp"
target_compile_options(mapf PRIVATE -Wall -Wextra)
target_link_libraries(mapf PRIVATE sfml-graphics sfml-window sfml-system)

add_executable(mapf_bench
    tests/bench_pipeline.cpp
    src/core/Grid.cpp
    src/core/World.cpp
    src/core/DistanceCache.cpp
    src/planning/AStar.cpp
    src/planning/GoalAssigner.cpp
    src/planning/PrioritizedPlanner.cpp
    src/planning/ReservationTable.cpp
    src/sim/PlanOrchestrator.cpp
    src/sim/Simulation.cpp
)
target_include_directories(mapf_bench PRIVATE src)
target_compile_options(mapf_bench PRIVATE -Wall -Wextra)
