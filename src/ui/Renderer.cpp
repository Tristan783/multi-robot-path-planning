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

    sf::RectangleShape border({w * cellSize_, h * cellSize_});
    border.setPosition(0.f, 0.f);
    border.setFillColor(sf::Color::Transparent);
    border.setOutlineThickness(1.5f);
    border.setOutlineColor(sf::Color(46, 58, 84));
    t.draw(border);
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

        auto [angIt, inserted] = robotAngleDeg_.try_emplace(robot.id, 0.f);
        if (dirX != 0.f || dirY != 0.f) {
            const float targetDeg = std::atan2(dirY, dirX) * (180.f / 3.14159265f);
            if (inserted) {
                angIt->second = targetDeg;
            } else {
                float diff = targetDeg - angIt->second;
                while (diff > 180.f)  diff -= 360.f;
                while (diff < -180.f) diff += 360.f;
                angIt->second += diff * 0.28f;
            }
        }
        const float angle = angIt->second;

        // Dimensions du rover vu de dessus
        const float bodyL = cellSize_ * 0.66f;
        const float bodyW = cellSize_ * 0.50f;
        const float trackL = cellSize_ * 0.60f;
        const float trackW = cellSize_ * 0.13f;
        const float trackOffset = bodyW * 0.5f + trackW * 0.25f;

        // Anneau de sélection en mode DedicatedGoal
        if (ui.editModeIndex == 3 && robot.id == ui.selectedRobot) {
            const float selR = cellSize_ * 0.48f;
            sf::CircleShape sel(selR);
            sel.setOrigin(selR, selR);
            sel.setPosition(cx, cy);
            sel.setFillColor(sf::Color::Transparent);
            sel.setOutlineThickness(2.0f);
            sel.setOutlineColor(sf::Color(255, 255, 255,
                                          static_cast<sf::Uint8>(175 + 75 * pulse)));
            t.draw(sel);
        }

        // Ombre portée orientée
        sf::RectangleShape shadow({bodyL + 3.f, bodyW + trackW});
        shadow.setOrigin((bodyL + 3.f) * 0.5f, (bodyW + trackW) * 0.5f);
        shadow.setPosition(cx + 2.f, cy + 3.f);
        shadow.setRotation(angle);
        shadow.setFillColor(sf::Color(0, 0, 0, 115));
        t.draw(shadow);

        // 2 chenilles latérales sombres
        auto drawTrack = [&](float sideSign) {
            sf::RectangleShape track({trackL, trackW});
            track.setOrigin(trackL * 0.5f, trackW * 0.5f - sideSign * trackOffset);
            track.setPosition(cx, cy);
            track.setRotation(angle);
            track.setFillColor(sf::Color(13, 17, 26));
            track.setOutlineThickness(1.f);
            track.setOutlineColor(sf::Color(46, 56, 77));
            t.draw(track);
        };
        drawTrack(-1.f);
        drawTrack(+1.f);

        // Châssis principal coloré
        sf::RectangleShape chassis({bodyL, bodyW});
        chassis.setOrigin(bodyL * 0.5f, bodyW * 0.5f);
        chassis.setPosition(cx, cy);
        chassis.setRotation(angle);
        chassis.setFillColor(col);
        chassis.setOutlineThickness(1.5f);
        chassis.setOutlineColor(sf::Color(16, 20, 28));
        t.draw(chassis);

        // Panneau central sombre sur le toit (relief + contraste du numéro)
        const float deckL = bodyL * 0.58f;
        const float deckW = bodyW * 0.68f;
        sf::RectangleShape deck({deckL, deckW});
        deck.setOrigin(deckL * 0.5f + bodyL * 0.06f, deckW * 0.5f);
        deck.setPosition(cx, cy);
        deck.setRotation(angle);
        deck.setFillColor(sf::Color(23, 28, 38));
        t.draw(deck);

        // Visière / barre avant lumineuse indiquant le sens de marche
        const float visorL = bodyL * 0.14f;
        const float visorW = bodyW * 0.66f;
        sf::RectangleShape visor({visorL, visorW});
        visor.setOrigin(visorL * 0.5f - bodyL * 0.35f, visorW * 0.5f);
        visor.setPosition(cx, cy);
        visor.setRotation(angle);
        visor.setFillColor(sf::Color(242, 247, 255, 235));
        t.draw(visor);

        // Numéro du robot droit et centré
        if (fontLoaded_) {
            const unsigned fontPx = std::max(10u, static_cast<unsigned>(cellSize_ * 0.36f));
            sf::Text label(std::to_string(robot.id), font_, fontPx);
            label.setFillColor(sf::Color(242, 246, 255));
            const sf::FloatRect b = label.getLocalBounds();
            label.setOrigin(b.left + b.width * 0.5f, b.top + b.height * 0.5f);
            label.setPosition(cx, cy);
            t.draw(label);
        }
    }
}

}  // namespace mapf
