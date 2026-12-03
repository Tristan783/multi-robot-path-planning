// ============================================================================
// main.cpp : point d'entrée. Volontairement minimal.
// ============================================================================
#include "ui/App.hpp"

int main() {
    mapf::App app(/*gridW=*/30, /*gridH=*/20, /*cellSize=*/32.f);
    app.run();
    return 0;
}
