#include "ui/Renderer.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>

namespace mapf {

namespace {

float smoothstep(float u) {
    const float t = std::clamp(u, 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

sf::Color hsvToRgb(float hDeg, float s, float v) {
    const float h = std::fmod(std::fmod(hDeg, 360.f) + 360.f, 360.f) / 60.f;
    const int i = static_cast<int>(std::floor(h));
    const float f = h - static_cast<float>(i);
    const float p = v * (1.f - s);
    const float q = v * (1.f - s * f);
    const float t = v * (1.f - s * (1.f - f));
    float r = 0.f, g = 0.f, b = 0.f;
    switch (i % 6) {
        case 0: r = v; g = t; b = p; break;
        case 1: r = q; g = v; b = p; break;
        case 2: r = p; g = v; b = t; break;
        case 3: r = p; g = q; b = v; break;
        case 4: r = t; g = p; b = v; break;
        case 5: r = v; g = p; b = q; break;
    }
    return sf::Color(static_cast<sf::Uint8>(r * 255.f),
                     static_cast<sf::Uint8>(g * 255.f),
                     static_cast<sf::Uint8>(b * 255.f));
}

void appendQuadLine(sf::VertexArray& va,
                    sf::Vector2f p1,
                    sf::Vector2f p2,
                    float thickness,
                    sf::Color color) {
    const sf::Vector2f dir = p2 - p1;
    const float len = std::sqrt(dir.x * dir.x + dir.y * dir.y);
    if (len <= 0.0001f) return;
    const sf::Vector2f offset(-dir.y / len * (thickness * 0.5f),
                               dir.x / len * (thickness * 0.5f));
    va.append(sf::Vertex(p1 + offset, color));
    va.append(sf::Vertex(p2 + offset, color));
    va.append(sf::Vertex(p2 - offset, color));
    va.append(sf::Vertex(p1 - offset, color));
}

void appendCornerDot(sf::VertexArray& va,
                     sf::Vector2f center,
                     float halfSize,
                     sf::Color color) {
    va.append(sf::Vertex({center.x - halfSize, center.y - halfSize}, color));
    va.append(sf::Vertex({center.x + halfSize, center.y - halfSize}, color));
    va.append(sf::Vertex({center.x + halfSize, center.y + halfSize}, color));
    va.append(sf::Vertex({center.x - halfSize, center.y + halfSize}, color));
}

void appendRect(sf::VertexArray& va,
                float left,
                float top,
                float right,
                float bottom,
                sf::Color color) {
    va.append(sf::Vertex({left, top}, color));
    va.append(sf::Vertex({right, top}, color));
    va.append(sf::Vertex({right, bottom}, color));
    va.append(sf::Vertex({left, bottom}, color));
}

}  // namespace

Renderer::Renderer(float cellSize) : cellSize_(cellSize) {
    const char* candidates[] = {
        "C:/Windows/Fonts/consola.ttf",
        "C:/Windows/Fonts/segoeui.ttf",
        "C:/Windows/Fonts/arial.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationMono-Regular.ttf",
    };
    for (const char* path : candidates) {
        if (font_.loadFromFile(path)) {
            fontLoaded_ = true;
            break;
        }
    }
}

sf::Color Renderer::robotColor(RobotId id) {
    static const sf::Color palette[] = {
        sf::Color( 34, 211, 238), // 0: Cyan
        sf::Color(251, 113, 133), // 1: Coral
        sf::Color( 52, 211, 153), // 2: Emerald
        sf::Color(251, 191,  36), // 3: Amber
        sf::Color(167, 139, 250), // 4: Violet
        sf::Color(251, 146,  60), // 5: Orange
        sf::Color(244, 114, 182), // 6: Pink
        sf::Color(163, 230,  53), // 7: Lime
        sf::Color( 96, 165, 250), // 8: Sky
        sf::Color( 45, 212, 191), // 9: Teal
    };
    constexpr int count = static_cast<int>(sizeof(palette) / sizeof(palette[0]));
    if (id >= 0 && id < count) {
        return palette[id];
    }
    const int safeId = std::max(0, id);
    return hsvToRgb(static_cast<float>(safeId) * 137.508f, 0.72f, 0.95f);
}

void Renderer::draw(sf::RenderTarget& target,
                    const World& world,
                    const Simulation& sim,
                    const RenderUiState& ui) {
    drawGrid(target, world.grid());
    drawHover(target, world, ui);
    drawGoals(target, world, ui.animTimeSec);
    drawPaths(target, world, sim);
    drawRobots(target, world, sim, ui);
    drawHud(target, world, sim, ui);
}

Cell Renderer::worldToCell(sf::Vector2f worldPos) const {
    return Cell{static_cast<int>(std::floor(worldPos.x / cellSize_)),
                static_cast<int>(std::floor(worldPos.y / cellSize_))};
}

Cell Renderer::pixelToCell(sf::Vector2i pixel) const {
    return worldToCell({static_cast<float>(pixel.x), static_cast<float>(pixel.y)});
}

void Renderer::drawGrid(sf::RenderTarget& t, const Grid& g) {
    const int w = g.width();
    const int h = g.height();
    const bool sizeChanged = (w != cachedGridW_ || h != cachedGridH_);

    if (sizeChanged) {
        const sf::Color floorA(22, 27, 38);
        const sf::Color floorB(25, 31, 44);
        gridQuads_.resize(static_cast<std::size_t>(w) * h * 4);
        for (int y = 0; y < h; ++y) {
            for (int x = 0; x < w; ++x) {
                const std::size_t base = static_cast<std::size_t>(y * w + x) * 4;
                const float left   = x * cellSize_;
                const float top    = y * cellSize_;
                const float right  = (x + 1) * cellSize_;
                const float bottom = (y + 1) * cellSize_;
                const sf::Color c = ((x + y) & 1) ? floorB : floorA;

                gridQuads_[base + 0] = sf::Vertex({left, top}, c);
                gridQuads_[base + 1] = sf::Vertex({right, top}, c);
                gridQuads_[base + 2] = sf::Vertex({right, bottom}, c);
                gridQuads_[base + 3] = sf::Vertex({left, bottom}, c);
            }
        }

        const sf::Color lineColor(255, 255, 255, 14);
        gridLines_.resize(static_cast<std::size_t>(w + 1 + h + 1) * 2);
        std::size_t v = 0;
        for (int x = 0; x <= w; ++x) {
            const float px = x * cellSize_;
            gridLines_[v++] = sf::Vertex({px, 0.f}, lineColor);
            gridLines_[v++] = sf::Vertex({px, h * cellSize_}, lineColor);
        }
        for (int y = 0; y <= h; ++y) {
            const float py = y * cellSize_;
            gridLines_[v++] = sf::Vertex({0.f, py}, lineColor);
            gridLines_[v++] = sf::Vertex({w * cellSize_, py}, lineColor);
        }

        cachedGridW_ = w;
        cachedGridH_ = h;
    }

    const std::size_t journalEnd = g.journalEnd();
    if (sizeChanged || journalEnd != cachedWallJournal_) {
        wallDetails_.clear();
        const sf::Color shadowCol(6, 8, 13, 150);
        const sf::Color bevelCol(78, 92, 124);
        const sf::Color faceCol(39, 47, 65);
        const float pad = std::max(1.0f, cellSize_ * 0.04f);
        const float inset = std::max(2.0f, cellSize_ * 0.10f);
        const float shadowShift = std::max(2.0f, cellSize_ * 0.08f);

        for (int y = 0; y < h; ++y) {
            for (int x = 0; x < w; ++x) {
                if (!g.isBlockedIndex(y * w + x)) continue;
                const float l = x * cellSize_;
                const float top = y * cellSize_;
                const float r = (x + 1) * cellSize_;
                const float b = (y + 1) * cellSize_;

                appendRect(wallDetails_,
                           l + pad + shadowShift, top + pad + shadowShift,
                           r - pad + shadowShift, b - pad + shadowShift,
                           shadowCol);
                appendRect(wallDetails_,
                           l + pad, top + pad, r - pad, b - pad, bevelCol);
                appendRect(wallDetails_,
                           l + inset, top + inset, r - inset * 0.7f, b - inset * 0.7f,
                           faceCol);
            }
        }
        cachedWallJournal_ = journalEnd;
    }

    t.draw(gridQuads_);
    t.draw(gridLines_);
    t.draw(wallDetails_);
}

void Renderer::drawHover(sf::RenderTarget& t, const World& w, const RenderUiState& ui) {
    if (!ui.hoveredCell.has_value() || !w.grid().inBounds(*ui.hoveredCell)) return;
    const Cell c = *ui.hoveredCell;

    sf::Color accent(148, 163, 184);
    switch (ui.editModeIndex) {
        case 0: accent = sf::Color(148, 163, 184); break;
        case 1: accent = sf::Color( 56, 189, 248); break;
        case 2: accent = sf::Color(251, 191,  36); break;
        case 3:
            accent = (ui.selectedRobot != ANY_ROBOT)
                ? robotColor(ui.selectedRobot)
                : sf::Color(244, 114, 182);
            break;
    }

    sf::RectangleShape rect({cellSize_ - 2.f, cellSize_ - 2.f});
    rect.setPosition(c.x * cellSize_ + 1.f, c.y * cellSize_ + 1.f);
    rect.setFillColor(sf::Color(accent.r, accent.g, accent.b, 35));
    rect.setOutlineThickness(1.5f);
    rect.setOutlineColor(sf::Color(accent.r, accent.g, accent.b, 165));
    t.draw(rect);
}

void Renderer::drawGoals(sf::RenderTarget& t, const World& w, float animTimeSec) {
    const float pulse = 0.5f + 0.5f * std::sin(animTimeSec * 3.2f);
    const sf::Color sharedColor(245, 208, 96);

    for (const Goal& goal : w.goals()) {
        const float cx = (goal.pos.x + 0.5f) * cellSize_;
        const float cy = (goal.pos.y + 0.5f) * cellSize_;

        if (goal.done) {
            const float r = cellSize_ * 0.22f;
            sf::CircleShape doneRing(r, 4);
            doneRing.setOrigin(r, r);
            doneRing.setPosition(cx, cy);
            doneRing.setFillColor(sf::Color::Transparent);
            doneRing.setOutlineThickness(1.5f);
            doneRing.setOutlineColor(sf::Color(52, 211, 153, 80));
            t.draw(doneRing);
            continue;
        }

        const sf::Color col = goal.isShared() ? sharedColor : robotColor(goal.owner);

        const float haloR = cellSize_ * (0.33f + 0.05f * pulse);
        sf::CircleShape halo(haloR, 4);
        halo.setOrigin(haloR, haloR);
        halo.setPosition(cx, cy);
        halo.setFillColor(sf::Color(col.r, col.g, col.b, 48));
        t.draw(halo);

        const float bodyR = cellSize_ * 0.25f;
        sf::CircleShape diamond(bodyR, 4);
        diamond.setOrigin(bodyR, bodyR);
        diamond.setPosition(cx, cy);
        diamond.setFillColor(col);
        t.draw(diamond);

        const float innerR = cellSize_ * 0.11f;
        sf::CircleShape inner(innerR, 4);
        inner.setOrigin(innerR, innerR);
        inner.setPosition(cx, cy);
        inner.setFillColor(sf::Color(18, 22, 32));
        t.draw(inner);

        if (goal.isShared()) {
            const float dotR = std::max(1.5f, cellSize_ * 0.045f);
            sf::CircleShape dot(dotR);
            dot.setOrigin(dotR, dotR);
            dot.setPosition(cx, cy);
            dot.setFillColor(sf::Color(255, 250, 225));
            t.draw(dot);
        }
    }
}

void Renderer::drawPaths(sf::RenderTarget& t, const World& w, const Simulation& s) {
    const auto& plans = s.plans();
    if (plans.empty()) return;

    sf::VertexArray glowQuads(sf::Quads);
    sf::VertexArray coreQuads(sf::Quads);

    const float glowThickness = std::max(5.f, cellSize_ * 0.24f);
    const float coreThickness = std::max(2.2f, cellSize_ * 0.10f);
    const float pastThickness = std::max(1.5f, cellSize_ * 0.06f);
    const float halfCell = cellSize_ * 0.5f;
    const Time curT = s.currentTime();

    for (const Robot& robot : w.robots()) {
        const auto idx = static_cast<std::size_t>(robot.id);
        if (idx >= plans.size()) continue;
        const Path& path = plans[idx];
        if (path.size() < 2) continue;

        const sf::Color c = robotColor(robot.id);
        const sf::Color glowCol(c.r, c.g, c.b, 42);
        const sf::Color coreCol(c.r, c.g, c.b, 200);
        const sf::Color pastCol(c.r, c.g, c.b, 40);

        for (std::size_t i = 0; i + 1 < path.size(); ++i) {
            if (path[i] == path[i + 1]) continue;
            const sf::Vector2f p1(path[i].x * cellSize_ + halfCell,
                                  path[i].y * cellSize_ + halfCell);
            const sf::Vector2f p2(path[i + 1].x * cellSize_ + halfCell,
                                  path[i + 1].y * cellSize_ + halfCell);

            if (static_cast<Time>(i) < curT) {
                appendQuadLine(coreQuads, p1, p2, pastThickness, pastCol);
            } else {
                appendQuadLine(glowQuads, p1, p2, glowThickness, glowCol);
                appendQuadLine(coreQuads, p1, p2, coreThickness, coreCol);
                appendCornerDot(coreQuads, p1, coreThickness * 0.5f, coreCol);
            }
        }
    }

    t.draw(glowQuads);
    t.draw(coreQuads);
}

void Renderer::drawRobots(sf::RenderTarget& t,
                          const World& w,
                          const Simulation& s,
                          const RenderUiState& ui) {
    const float pulse = 0.5f + 0.5f * std::sin(ui.animTimeSec * 4.5f);
    const float alpha = smoothstep(s.stepProgress());
    const auto& plans = s.plans();
    const Time curT = s.currentTime();

    for (const Robot& robot : w.robots()) {
        float gx = static_cast<float>(robot.pos.x);
        float gy = static_cast<float>(robot.pos.y);
        float dirX = 0.f;
        float dirY = 0.f;

        const auto idx = static_cast<std::size_t>(robot.id);
        if (idx < plans.size() && !plans[idx].empty()) {
            const Path& path = plans[idx];
            const std::size_t s0 = std::min<std::size_t>(static_cast<std::size_t>(std::max(0, curT)),
                                                         path.size() - 1);
            const std::size_t s1 = std::min<std::size_t>(s0 + 1, path.size() - 1);
            if (s.isRunning() && s1 > s0) {
                gx = static_cast<float>(path[s0].x) +
                     static_cast<float>(path[s1].x - path[s0].x) * alpha;
                gy = static_cast<float>(path[s0].y) +
                     static_cast<float>(path[s1].y - path[s0].y) * alpha;
            }
            if (s1 > s0 && path[s1] != path[s0]) {
                dirX = static_cast<float>(path[s1].x - path[s0].x);
                dirY = static_cast<float>(path[s1].y - path[s0].y);
            }
        }

        const float cx = (gx + 0.5f) * cellSize_;
        const float cy = (gy + 0.5f) * cellSize_;
        const sf::Color col = robotColor(robot.id);

        // Ombre douce
        const float shadowR = cellSize_ * 0.36f;
        sf::CircleShape shadow(shadowR);
        shadow.setOrigin(shadowR, shadowR);
        shadow.setPosition(cx + 1.5f, cy + 2.5f);
        shadow.setFillColor(sf::Color(0, 0, 0, 115));
        t.draw(shadow);

        // Halo coloré
        const float auraR = cellSize_ * 0.44f;
        sf::CircleShape aura(auraR);
        aura.setOrigin(auraR, auraR);
        aura.setPosition(cx, cy);
        aura.setFillColor(sf::Color(col.r, col.g, col.b, 42));
        t.draw(aura);

        // Anneau de sélection en mode DedicatedGoal
        if (ui.editModeIndex == 3 && robot.id == ui.selectedRobot) {
            const float selR = cellSize_ * 0.45f;
            sf::CircleShape sel(selR);
            sel.setOrigin(selR, selR);
            sel.setPosition(cx, cy);
            sel.setFillColor(sf::Color::Transparent);
            sel.setOutlineThickness(2.0f);
            sel.setOutlineColor(sf::Color(255, 255, 255,
                                          static_cast<sf::Uint8>(175 + 75 * pulse)));
            t.draw(sel);
        }

        // Châssis sombre avec bordure colorée
        const float bodyR = cellSize_ * 0.32f;
        sf::CircleShape body(bodyR);
        body.setOrigin(bodyR, bodyR);
        body.setPosition(cx, cy);
        body.setFillColor(sf::Color(18, 23, 34));
        body.setOutlineThickness(std::max(2.2f, cellSize_ * 0.085f));
        body.setOutlineColor(col);
        t.draw(body);

        // Indicateur de direction si en mouvement vers une autre case
        if (dirX != 0.f || dirY != 0.f) {
            const float ledR = std::max(2.0f, cellSize_ * 0.07f);
            sf::CircleShape led(ledR);
            led.setOrigin(ledR, ledR);
            led.setPosition(cx + dirX * (cellSize_ * 0.24f),
                            cy + dirY * (cellSize_ * 0.24f));
            led.setFillColor(sf::Color(255, 255, 255, 230));
            t.draw(led);
        }

        // Numéro du robot centré
        if (fontLoaded_) {
            const unsigned fontPx = std::max(10u, static_cast<unsigned>(cellSize_ * 0.38f));
            sf::Text label(std::to_string(robot.id), font_, fontPx);
            label.setFillColor(sf::Color(240, 245, 255));
            const sf::FloatRect b = label.getLocalBounds();
            label.setOrigin(b.left + b.width * 0.5f, b.top + b.height * 0.5f);
            label.setPosition(cx, cy);
            t.draw(label);
        }
    }
}

void Renderer::drawHud(sf::RenderTarget& t,
                       const World& w,
                       const Simulation& s,
                       const RenderUiState& ui) {
    const float hudY = w.grid().height() * cellSize_;
    const float hudW = w.grid().width() * cellSize_;

    sf::RectangleShape bg({hudW, HUD_HEIGHT});
    bg.setPosition(0.f, hudY);
    bg.setFillColor(sf::Color(13, 17, 25));
    t.draw(bg);

    sf::RectangleShape sep({hudW, 1.5f});
    sep.setPosition(0.f, hudY);
    sep.setFillColor(sf::Color(37, 48, 71));
    t.draw(sep);

    if (!fontLoaded_) return;

    int doneGoals = 0;
    for (const Goal& g : w.goals()) {
        if (g.done) ++doneGoals;
    }

    std::size_t makespan = 0;
    for (const Path& p : s.plans()) {
        if (p.size() > 1) {
            makespan = std::max(makespan, p.size() - 1);
        }
    }

    // Badge PLAY / PAUSE
    const bool playing = s.isRunning();
    sf::RectangleShape badge({58.f, 18.f});
    badge.setPosition(10.f, hudY + 8.f);
    badge.setFillColor(playing ? sf::Color(16, 185, 129) : sf::Color(245, 158, 11));
    t.draw(badge);

    sf::Text badgeText(playing ? "PLAY" : "PAUSE", font_, 12);
    badgeText.setFillColor(sf::Color(13, 17, 25));
    badgeText.setStyle(sf::Text::Bold);
    const sf::FloatRect bb = badgeText.getLocalBounds();
    badgeText.setOrigin(bb.left + bb.width * 0.5f, bb.top + bb.height * 0.5f);
    badgeText.setPosition(10.f + 29.f, hudY + 8.f + 9.f);
    t.draw(badgeText);

    const FrameStats& stats = ui.frameStats;
    char line1[256];
    const std::string modeStr(ui.modeLabel);
    std::snprintf(line1, sizeof(line1),
                  "FPS:%4.0f  Frame:%5.2fms  Render:%4.2fms  |  Mode:%-13s  |  t=%d/%zu  R:%zu  G:%d/%zu",
                  stats.fps,
                  stats.frame.emaMs,
                  stats.render.emaMs,
                  modeStr.c_str(),
                  s.currentTime(),
                  makespan,
                  w.robots().size(),
                  doneGoals,
                  w.goals().size());

    const ReplanStats& rs = s.replanStats();
    char line2[256];
    sf::Color line2Color(165, 178, 200);
    if (rs.total.count == 0) {
        std::snprintf(line2, sizeof(line2), "Replan #0  (edits plan automatically, or press R)");
    } else {
        std::snprintf(line2, sizeof(line2),
                      "Replan #%zu  Tot:%5.2f (avg %5.2f max %5.2f)  Cache:%4.2f/%4.2f  Assign:%5.2f/%5.2f  Plan:%5.2f/%5.2f ms",
                      rs.total.count,
                      rs.total.lastMs,
                      rs.total.emaMs,
                      rs.total.maxMs,
                      rs.cache.lastMs,
                      rs.cache.emaMs,
                      rs.assign.lastMs,
                      rs.assign.emaMs,
                      rs.plan.lastMs,
                      rs.plan.emaMs);
        if (rs.total.lastMs < 8.0) {
            line2Color = sf::Color(52, 211, 153);
        } else if (rs.total.lastMs <= 16.0) {
            line2Color = sf::Color(251, 191, 36);
        } else {
            line2Color = sf::Color(251, 113, 133);
        }
    }

    const OrchestratorStatus& os = s.orchestratorStatus();
    const char* lvlStr = "L0";
    switch (os.lastLevel) {
        case ReplanLevel::None:           lvlStr = "L0"; break;
        case ReplanLevel::LocalRepair:    lvlStr = "L1"; break;
        case ReplanLevel::ReplanPaths:    lvlStr = "L2"; break;
        case ReplanLevel::FullReoptimize: lvlStr = "L3"; break;
    }
    const int driftPct = static_cast<int>(std::round(os.driftRatio * 100.0));

    char line3[256];
    if (rs.total.count > 0 && rs.total.emaMs > 0.0) {
        const char* domName = "Cache";
        double domMs = rs.cache.emaMs;
        if (rs.assign.emaMs > domMs) {
            domName = "Assign";
            domMs = rs.assign.emaMs;
        }
        if (rs.plan.emaMs > domMs) {
            domName = "Plan";
            domMs = rs.plan.emaMs;
        }
        const int pct = std::min(100, static_cast<int>(std::round(100.0 * domMs / rs.total.emaMs)));
        std::snprintf(line3, sizeof(line3),
                      "Orch:%s (L1:%zu L2:%zu L3:%zu) Drift:%d%% Stale:%zu  |  Bottleneck:%s(%d%%)  |  F11:Full",
                      lvlStr, os.level1Count, os.level2Count, os.level3Count,
                      driftPct, os.staleGoals, domName, pct);
    } else {
        std::snprintf(line3, sizeof(line3),
                      "Orch:%s (L1:%zu L2:%zu L3:%zu) Drift:%d%% Stale:%zu  |  [1-4]Mode [Space]Play [R]Plan [F11]Full",
                      lvlStr, os.level1Count, os.level2Count, os.level3Count,
                      driftPct, os.staleGoals);
    }

    auto drawTextLine = [&](const char* str, float xOffset, float yOffset, sf::Color color) {
        sf::Text text(str, font_, 13);
        text.setFillColor(color);
        text.setPosition(xOffset, hudY + yOffset);
        t.draw(text);
    };

    drawTextLine(line1, 78.f, 9.f,  sf::Color(226, 232, 240));
    drawTextLine(line2, 10.f, 30.f, line2Color);
    drawTextLine(line3, 10.f, 50.f, sf::Color(148, 163, 184));
}

}  // namespace mapf
