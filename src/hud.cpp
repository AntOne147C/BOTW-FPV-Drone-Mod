#include "hud.h"
#include "artist.h"
#include "profile.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <thread>

namespace {
constexpr float kMargin = 36; // at 1080p, like every size here; everything is scaled from there

const wchar_t* windName(float speed, float angle) {
    if (speed * 3.6f < 2) return L"CALM";
    const float a = std::fabs(angle);
    return a < kPi / 4 ? L"TAILWIND" : a > kPi * 3 / 4 ? L"HEADWIND" : angle > 0 ? L"FROM LEFT" : L"FROM RIGHT";
}

// The same on a dark plate: one block of the display
template <class Draw>
Placed block(float w, float h, float scale, float x, float y, Draw draw, BYTE opacity = 165) {
    return canvas(w, h, scale, x, y, [&](Graphics& g, const Artist& art) {
        art.box(1, 1, w - 2, h - 2, std::min(24.0f, h / 2 - 1), Color(opacity, 12, 17, 23));
        draw(g, art);
    });
}
}

template <class Paint>
Shown Hud::keep(Slot slot, uint64_t key, float x, float y, Paint paint) {
    Kept& kept = m_kept[slot];
    if (!kept.panel || kept.key != key) {
        auto fresh = std::make_shared<Panel>(paint().panel);
        fresh->version = newVersion();
        kept = { key, std::move(fresh) };
    }
    return { kept.panel, static_cast<int>(x), static_cast<int>(y) };
}

// What the pilot does: throttle and yaw on the left stick, pitch and roll on the right one. Above the speed.
struct PilotBlock { std::vector<int> actions; float height; };
static PilotBlock pilotBlock(const HudData& data) {
    std::vector<int> shown;
    for (int i = 0; i < Controls::kActions && data.stickView == StickView::Buttons; ++i) {
        const bool useless = (i == RadioMap::Magnet && !data.magnet) || (i == RadioMap::Interact && !data.interactions) || (i == RadioMap::Mode && airframeOf(data.model).assisted) || ((i == RadioMap::Laser || i == RadioMap::NextShot) && !data.armed) || ((i == RadioMap::UseRune || i == RadioMap::NextRune) && data.runes == 0);
        if (!data.names[i].empty() && !useless) shown.push_back(i);
    }
    const int rows = (static_cast<int>(shown.size()) + 1) / 2;
    return { shown, 172.0f + (rows > 0 ? rows * 28 + 12 : 0) };
}
static Placed paintSticks(const HudData& data, const PilotBlock& what, float scale) {
    const wchar_t* const labels[Controls::kActions] = { L"Land", L"Mode", L"Recover", L"View", L"Use power", L"Next power", L"Tilt up", L"Tilt down", L"Record", L"Laser", L"Ammunition", L"Lock on", L"Magnet", L"Interact", L"Map" };
    static_assert(sizeof(labels) / sizeof(*labels) == RadioMap::Map + 1);
    constexpr float w = 322, size = 122, row = 28;
    const std::vector<int>& shown = what.actions;
    return block(w, what.height, scale, 0, 0, [&](Graphics&, const Artist& art) {
        const float sticks[2][2] = { { data.sticks.yaw, data.sticks.throttle }, { data.sticks.roll, data.sticks.pitch } };
        for (int i = 0; i < 2; ++i) {
            const float x = i ? 233.0f : 89.0f, y = 80, reach = size / 2 - 13;
            const float px = x + std::clamp(sticks[i][0], -1.0f, 1.0f) * reach, py = y - std::clamp(sticks[i][1], -1.0f, 1.0f) * reach;
            art.box(x - size / 2, y - size / 2, size, size, 16, Color(60, 120, 170, 190));
            art.line(x - reach, y, x + reach, y, 2, kGroove);
            art.line(x, y - reach, x, y + reach, 2, kGroove);
            art.line(x, y, px, py, 4, fade(kAccent, 0.55f));
            art.disc(px, py, 14, fade(kAccent, 0.35f));
            art.disc(px, py, 9, kWhite);
            art.text(i ? L"PITCH / ROLL" : L"THROTTLE / YAW", x, 155, 13, kSoft);
        }
        for (size_t i = 0; i < shown.size(); ++i) {
            const int action = shown[i];
            const bool held = data.held[action];
            const float x = i & 1 ? 170.0f : 16.0f, y = 174 + (i / 2) * row;
            art.box(x, y, 50, 22, 7, held ? kAccent : Color(60, 206, 216, 223));
            art.text(data.names[action], x + 25, y + 10.5f, 13, held ? Color(255, 12, 17, 23) : kWhite, StringAlignmentCenter, true);
            art.text(labels[action], x + 57, y + 10.5f, 14, kWhite, StringAlignmentNear);
        }
    }, 205); // small letters
}

void Hud::update(const HudData& data, float dt) {
    dt = std::clamp(dt, 0.0f, 0.1f);
    if (!m_started) {
        m_shown = data;
        m_started = true;
    }
    m_time = std::fmod(m_time + dt, 3600.0f);
    m_appear = std::min(1.0f, m_appear + dt / 0.6f);
    m_icon = data.weather == m_shown.weather ? std::min(1.0f, m_icon + dt / 0.45f) : 0.0f;
    const bool changed[4] = { data.model != m_shown.model, data.acro != m_shown.acro, data.realistic != m_shown.realistic || data.onlyGround != m_shown.onlyGround, data.chase != m_shown.chase || data.cameraTilt != m_shown.cameraTilt };
    for (int i = 0; i < 4; ++i) {
        m_flash[i] = changed[i] ? 1.0f : std::max(0.0f, m_flash[i] - dt / 1.2f);
    }
    m_runeFlash = data.rune != m_shown.rune ? 1.0f : std::max(0.0f, m_runeFlash - dt / 0.5f);
    for (int i = 0; i < 2; ++i) {
        m_bombFlash[i] = data.bombs[i] != m_shown.bombs[i] ? 1.0f : std::max(0.0f, m_bombFlash[i] - dt / 0.8f);
    }
    if (data.stunned > 0.15f) {
        m_worst = m_shown.stunned > 0.15f ? std::max(m_worst, data.stunned) : data.stunned;
        m_lost = true;
    } else if (data.atEdge && m_warning < 0.05f) {
        m_lost = false;
    }
    const bool warn = data.stunned > 0.15f || (data.atEdge && !m_lost);
    m_warning = std::clamp(m_warning + (warn ? dt / 0.12f : -dt / 0.4f), 0.0f, 1.0f);

    HudData shown = data;
    shown.speed = m_shown.speed + (data.speed - m_shown.speed) * toward(dt, 0.08f);
    shown.power = m_shown.power + (data.power - m_shown.power) * toward(dt, 0.06f);
    shown.climb = m_shown.climb + (data.climb - m_shown.climb) * toward(dt, 0.2f);
    shown.altitude = m_shown.altitude + (data.altitude - m_shown.altitude) * toward(dt, 0.12f);
    shown.windSpeed = m_shown.windSpeed + (data.windSpeed - m_shown.windSpeed) * toward(dt, 0.5f);
    shown.windAngle = wrap(m_shown.windAngle + wrap(data.windAngle - m_shown.windAngle) * toward(dt, 0.15f));
    if (data.stunned <= 0) shown.struck = m_shown.struck; // while the warning fades out
    m_shown = shown;
    m_windTravel = std::fmod(m_windTravel + m_shown.windSpeed * dt, 10000.0f);
    m_turned = std::fmod(m_turned + (4 + 26 * m_shown.power) * dt, 2 * kPi);
}

std::vector<Shown> Hud::paint(int screenWidth, int screenHeight) {
    std::vector<Shown> out;
    if (!startGdiplus()) {
        return out;
    }
    const float scale = std::clamp(std::min(screenHeight, screenWidth * 9 / 16) / 1080.0f, 0.4f, 3.0f);
    const float width = static_cast<float>(screenWidth), height = static_cast<float>(screenHeight), margin = kMargin * scale;
    const float hidden = std::pow(1 - m_appear, 3.0f) * scale; // blocks come from their edge of the screen
    wchar_t number[32];
    const auto frames = [&](float perSecond) { return static_cast<int>(m_time * perSecond); }; // of what moves by itself
    if (m_shown.stickView != StickView::Off) {
        const PilotBlock what = pilotBlock(m_shown);
        Key key;
        key.add(scale).add(m_shown.stickView);
        for (const float stick : { m_shown.sticks.yaw, m_shown.sticks.throttle, m_shown.sticks.roll, m_shown.sticks.pitch }) key.steps(stick, 96 * scale);
        for (const int action : what.actions) key.add(action).add(m_shown.names[action]).add(m_shown.held[action]);
        out.push_back(keep(Pilot, key.value, margin - hidden * 340, height - (kMargin + 196 + 14 + what.height) * scale, [&] { return paintSticks(m_shown, what, scale); }));
    }
    if (!m_shown.blocks) return out;

    { // speed and power, bottom left
        constexpr float w = 236, h = 196;
        Key key;
        key.add(scale).steps(m_shown.speed, 3.6f).steps(m_shown.speed / std::max(1.0f, m_shown.topSpeed), 340 * scale).steps(m_shown.power, 96);
        out.push_back(keep(Speed, key.value, margin - hidden * 300, height - margin - h * scale, [&] { return block(w, h, scale, 0, 0, [&](Graphics&, const Artist& art) {
            constexpr float x = 98, y = 104, radius = 72;
            const float share = std::clamp(m_shown.speed / std::max(1.0f, m_shown.topSpeed), 0.0f, 1.0f);
            const Color color = heat((share - 0.3f) / 0.7f);
            art.arc(x, y, radius, 135, 270, 9, kGroove);
            for (int i = 0; i <= 10; ++i) {
                const float a = (135 + 27.0f * i) * kPi / 180;
                art.line(x + std::cos(a) * 60, y + std::sin(a) * 60, x + std::cos(a) * 64, y + std::sin(a) * 64, 2, fade(kSoft, 0.7f));
            }
            if (share > 0.004f) {
                art.arc(x, y, radius, 135, 270 * share, 9, color);
            }
            const float tip = (135 + 270 * share) * kPi / 180;
            art.disc(x + std::cos(tip) * radius, y + std::sin(tip) * radius, 12, fade(color, 0.35f));
            art.disc(x + std::cos(tip) * radius, y + std::sin(tip) * radius, 6.5f, kWhite);
            swprintf_s(number, L"%.0f", m_shown.speed * 3.6f);
            art.text(number, x, y - 6, 46, kWhite, StringAlignmentCenter, true);
            art.text(L"km/h", x, y + 28, 18, kSoft);
            // Power of the motors: small bricks that light up
            constexpr int kBricks = 12;
            for (int i = 0; i < kBricks; ++i) {
                const float level = std::clamp(m_shown.power * kBricks - i, 0.0f, 1.0f);
                const float by = 148 - i * 10.0f;
                art.box(195, by, 20, 7, 2.5f, kGroove);
                if (level > 0) art.box(195, by, 20, 7, 2.5f, fade(heat((i + 0.5f) / kBricks), level));
            }
            art.text(L"PWR", 205, 170, 14, kSoft);
        }); }));
    }

    { // altitude, in the middle of the right side: a ladder that scrolls behind a fixed mark
        constexpr float w = 178, h = 236;
        Key key;
        key.add(scale).steps(m_shown.altitude, 10 * std::max(1.0f, scale)).add(m_shown.aboveGround).add(std::fabs(m_shown.climb) > 0.4f ? frames(30) : -1);
        out.push_back(keep(Altitude, key.value, width - margin - w * scale + hidden * 300, (height - h * scale) * 0.46f, [&] { return block(w, h, scale, 0, 0, [&](Graphics& g, const Artist& art) {
            constexpr float left = 20, middle = 104, half = 88, metre = 5;
            const GraphicsState state = g.Save();
            g.SetClip(RectF(left - 4, middle - half - 8, 64, half * 2 + 16), CombineModeIntersect);
            const int first = static_cast<int>(std::floor((m_shown.altitude - half / metre) / 2)) * 2;
            for (int m = first; m < m_shown.altitude + half / metre + 2; m += 2) {
                const float y = middle - (m - m_shown.altitude) * metre;
                const float alpha = 1 - std::fabs(y - middle) / half;
                if (alpha <= 0) continue;
                const bool major = m % 10 == 0;
                art.line(left, y, left + (major ? 16 : 8), y, major ? 3.0f : 2.0f, fade(m < 0 ? Color(255, 200, 120, 90) : kWhite, alpha * 1.3f));
                if (major) {
                    swprintf_s(number, L"%d", m);
                    art.text(number, left + 21, y, 15, fade(kSoft, alpha * 1.3f), StringAlignmentNear);
                }
            }
            g.Restore(state);
            const PointF mark[] = { { left + 66, middle - 9 }, { left + 54, middle }, { left + 66, middle + 9 } };
            art.polygon(mark, 3, kAccent);
            swprintf_s(number, L"%.*f", m_shown.altitude < 9.95f && m_shown.altitude > -9.95f ? 1 : 0, m_shown.altitude);
            art.text(number, left + 68, middle, 38, kWhite, StringAlignmentNear, true);
            // Chevrons run up or down with the climb rate
            const float climb = m_shown.climb;
            if (std::fabs(climb) > 0.4f) {
                const float way = climb > 0 ? -1.0f : 1.0f;
                const float shift = fraction(m_time * std::clamp(std::fabs(climb) * 0.25f, 0.6f, 3.0f));
                for (int i = 0; i < 3; ++i) {
                    const float p = (i + shift) / 3;
                    const float y = middle + way * (42 + p * 30);
                    const float x = left + 100;
                    const Color color = fade(climb > 0 ? Color(255, 130, 230, 150) : Color(255, 255, 176, 96), std::sin(p * kPi));
                    art.line(x - 9, y - way * 5, x, y, 3, color);
                    art.line(x, y, x + 9, y - way * 5, 3, color);
                }
            }
            art.text(m_shown.aboveGround ? L"m above ground" : L"m above take-off", w / 2, 213, 17, kSoft);
        }); }));
    }

    { // weather and wind, top right
        constexpr float w = 322, h = 196;
        Key key;
        key.add(scale).add(m_shown.weather).add(m_shown.model).steps(m_icon, 60).steps(m_shown.windSpeed, 3.6f).steps(m_shown.windAngle, 60).add(frames(m_shown.windSpeed * 3.6f >= 2 ? 30.0f : 20.0f));
        out.push_back(keep(Air, key.value, width - margin - w * scale, margin - hidden * 260, [&] { return block(w, h, scale, 0, 0, [&](Graphics& g, const Artist& art) {
            const float t = m_icon - 1;
            const float pop = 1 + 2.7f * t * t * t + 1.7f * t * t; // overshoots a little, then settles
            const GraphicsState state = g.Save();
            g.TranslateTransform(86, 82);
            g.ScaleTransform(std::max(0.05f, pop), std::max(0.05f, pop));
            art.weather(m_shown.weather, 0, 0, m_time);
            g.Restore(state);
            art.text(weatherName(m_shown.weather), 86, 164, 19, kWhite);

            // Wind, seen from above with the drone's nose up
            constexpr float x = 232, y = 78, radius = 54;
            const float kmh = m_shown.windSpeed * 3.6f;
            const float strength = std::clamp(kmh / 50, 0.0f, 1.0f);
            const Color color = heat(strength);
            art.disc(x, y, radius, Color(60, 120, 170, 190));
            art.arc(x, y, radius, 0, 360, 2.5f, kGroove);
            art.line(x, y - radius - 4, x, y - radius + 6, 3, kWhite);
            const float dx = std::sin(m_shown.windAngle), dy = -std::cos(m_shown.windAngle); // where it goes
            if (kmh >= 2) {
                constexpr int kStreaks = 11;
                const float tail = 10 + 26 * strength;
                for (int i = 0; i < kStreaks; ++i) {
                    const float lane = ((i + 0.5f) / kStreaks * 2 - 1) * radius * 0.9f;
                    const float chord = std::sqrt(radius * radius - lane * lane) - 3;
                    const float way = fraction(scatter(i, 3) + m_windTravel * (0.09f + 0.04f * scatter(i, 7)));
                    const float head = (way * 2 - 1) * chord, back = std::max(-chord, head - tail);
                    art.line(x + dx * back - dy * lane, y + dy * back + dx * lane, x + dx * head - dy * lane, y + dy * head + dx * lane,
                        2.4f, fade(color, std::sin(way * kPi) * 0.95f));
                }
                // Arrow on the rim, pushed inwards by gusts, at the side the wind comes from
                const float push = 3 * std::sin(m_time * 5);
                const float bx = x - dx * (radius + 9 - push), by = y - dy * (radius + 9 - push);
                const PointF arrow[] = { { bx + dx * 18, by + dy * 18 }, { bx - dy * 11, by + dx * 11 }, { bx + dy * 11, by - dx * 11 } };
                art.polygon(arrow, 3, color);
            }
            art.drone(x, y, 1, m_shown.model, 0);
            swprintf_s(number, L"%.0f km/h", kmh);
            art.text(number, x, 154, 20, kWhite, StringAlignmentCenter, true);
            art.text(windName(m_shown.windSpeed, m_shown.windAngle), x, 176, 15, kSoft);
        }); }));
    }

    { // the drone and how it is set, top centre
        constexpr float w = 706, h = 62;
        Key key;
        key.add(scale).add(m_shown.model).add(m_shown.acro).add(m_shown.onlyGround).add(m_shown.realistic).add(m_shown.chase).add(m_shown.cameraTilt).add(frames(30));
        out.push_back(keep(Top, key.value, (width - w * scale) / 2, 24 * scale - hidden * 120, [&] { return block(w, h, scale, 0, 0, [&](Graphics&, const Artist& art) {
            const Airframe& frame = airframeOf(m_shown.model);
            const auto lit = [&](int i) { return m_flash[i] * (0.65f + 0.35f * std::sin(m_time * 14)); };
            art.drone(40, h / 2, 1 + 0.15f * m_flash[0], m_shown.model, m_turned);
            art.text(frame.name, 74, h / 2 - 1, 23, mix(kWhite, kAccent, lit(0)), StringAlignmentNear, true);
            const auto badge = [&](float x, float bw, const wchar_t* text, const Color& color, float flash) {
                art.box(x, 14, bw, h - 28, 11, fade(color, 0.22f + 0.5f * flash));
                art.text(text, x + bw / 2, h / 2 - 1, 17, mix(color, kWhite, 0.35f), StringAlignmentCenter, true);
            };
            const Color green(255, 130, 230, 150), orange(255, 255, 176, 96), violet(255, 190, 160, 255);
            badge(330, 80, frame.assisted ? L"GPS" : m_shown.acro ? L"ACRO" : L"ANGLE", frame.assisted ? green : m_shown.acro ? orange : kAccent, lit(1));
            badge(418, 152, m_shown.onlyGround ? L"GROUND ONLY" : m_shown.realistic ? L"REAL CRASHES" : L"SOFT CRASHES", m_shown.realistic ? orange : green, lit(2));
            const std::wstring tilt = L"FPV " + std::to_wstring(m_shown.cameraTilt) + static_cast<wchar_t>(0xB0); // degree sign
            badge(578, 110, m_shown.chase ? L"3RD" : tilt.c_str(), violet, lit(3));
        }); }));
    }

    if (m_shown.runes != 0 || m_shown.armed) { // the powers and the laser, next to the speed: the game has its map on the other side
        std::vector<Rune> all;
        for (int i = 1; i < static_cast<int>(Rune::Count); ++i) if (m_shown.runes >> i & 1) all.push_back(static_cast<Rune>(i));
        constexpr float h = 122, kFirst = 146, kStep = 34;
        const float strip = all.size() > 1 ? kFirst - 120 + all.size() * kStep : 0.0f, w = (all.empty() ? 0.0f : 120 + strip) + (m_shown.armed ? 108.0f : 0.0f);
        Key key;
        bool moves = m_shown.runeAtWork || m_runeFlash > 0;
        key.add(scale).add(m_shown.runes).add(m_shown.armed).add(m_shown.rune).add(m_shown.input).add(m_shown.shot);
        for (int i = 0; i < 2; ++i) {
            key.add(m_shown.bombs[i]);
            moves = moves || m_shown.bombs[i] != BombState::Ready || m_bombFlash[i] > 0;
        }
        for (const float part : { m_shown.runeRest, m_shown.charge, m_shown.cooling, m_shown.lightning, m_shown.lightningRest }) {
            key.steps(part, 200);
            moves = moves || part > 0;
        }
        for (const RadioMap::Action action : { RadioMap::UseRune, RadioMap::NextRune, RadioMap::Laser }) key.add(m_shown.names[action]);
        key.add(moves ? frames(60) : -1);
        out.push_back(keep(Power, key.value, margin + (236 + 14) * scale - hidden * 550, height - margin - h * scale, [&] { return block(w, h, scale, 0, 0, [&](Graphics& g, const Artist& art) {
            const Color idle(110, 206, 216, 223);
            const auto keyOf = [&](RadioMap::Action action, float x) { // long names go on top
                const std::wstring& name = m_shown.names[action];
                const bool wide = name.size() > 2;
                if (m_shown.input != HudData::Input::Radio) art.text(name, wide ? x : x - 27 - 3.0f * (name.size() - 1), wide ? 12.0f : 22.0f, wide ? 12.0f : 15.0f, kSoft, StringAlignmentCenter, true);
            };
            const auto bombOf = [&](Rune rune) { return rune == Rune::RoundBomb ? 0 : rune == Rune::CubeBomb ? 1 : -1; };
            const auto colorOf = [&](Rune rune) {
                const int bomb = bombOf(rune);
                const BombState state = bomb < 0 ? BombState::Ready : m_shown.bombs[bomb];
                const Vec3 tint = runeInfo(rune).tint;
                return state == BombState::Out ? mix(Color(255, 255, 176, 96), Color(255, 255, 92, 72), 0.5f + 0.5f * std::sin(m_time * 9)) : state == BombState::Recharging ? idle
                    : bomb >= 0 || rune == Rune::Laser ? kAccent : mix(Color(255, static_cast<BYTE>(tint.x), static_cast<BYTE>(tint.y), static_cast<BYTE>(tint.z)), kWhite, 0.15f);
            };
            const auto draw = [&](Rune rune, float x, float y, float size, const Color& color) {
                const GraphicsState before = g.Save();
                g.TranslateTransform(x, y);
                g.ScaleTransform(size, size);
                switch (rune) {
                    case Rune::RoundBomb:
                        art.disc(0, 0, 19, fade(color, 0.35f));
                        art.arc(0, 0, 19, 0, 360, 3.5f, color);
                        art.disc(0, 0, 5, color);
                        break;
                    case Rune::CubeBomb: {
                        art.box(-17, -17, 34, 34, 5, fade(color, 0.35f));
                        Pen edge(color, 3.5f);
                        edge.SetLineJoin(LineJoinRound);
                        g.DrawRectangle(&edge, -17.0f, -17.0f, 34.0f, 34.0f);
                        art.disc(0, 0, 5, color);
                        break;
                    }
                    case Rune::Magnesis: // a magnet
                        art.arc(0, -4, 13, 180, 180, 8, color);
                        for (const float side : { -13.0f, 13.0f }) {
                            art.line(side, -5, side, 8, 8, color);
                            art.line(side, 11, side, 17, 8, kWhite);
                        }
                        break;
                    case Rune::Stasis: // a padlock
                        art.arc(0, -6, 9, 180, 180, 4.5f, color);
                        for (const float side : { -9.0f, 9.0f }) art.line(side, -7, side, 0, 4.5f, color);
                        art.box(-15, -1, 30, 20, 5, color);
                        art.disc(0, 8, 3.5f, Color(255, 12, 17, 23));
                        break;
                    case Rune::Cryonis: // a snowflake
                        for (int i = 0; i < 6; ++i) {
                            const float a = i * 1.0471976f, cx = std::cos(a), cy = std::sin(a);
                            art.line(0, 0, cx * 19, cy * 19, 3, color);
                            for (const float turn : { -0.7f, 0.7f }) art.line(cx * 11, cy * 11, cx * 11 + std::cos(a + turn) * 7, cy * 11 + std::sin(a + turn) * 7, 2.5f, color);
                        }
                        break;
                    case Rune::Lightning: {
                        const PointF shape[] = { { 4, -21 }, { -12, 3 }, { -2, 3 }, { -6, 21 }, { 12, -5 }, { 2, -5 }, { 10, -21 } };
                        art.polygon(shape, static_cast<int>(std::size(shape)), color);
                        break;
                    }
                    default: // an eye
                        art.arc(0, 0, 19, 0, 360, 3.5f, color);
                        art.disc(0, 0, 7, color);
                        break;
                }
                g.Restore(before);
            };
            if (!all.empty()) {
                const Rune rune = m_shown.rune;
                constexpr float x = 62, y = 46;
                const int bomb = bombOf(rune);
                const bool out = bomb >= 0 && m_shown.bombs[bomb] == BombState::Out, wait = bomb >= 0 && m_shown.bombs[bomb] == BombState::Recharging;
                const float charge = rune == Rune::Lightning ? m_shown.lightning : rune == Rune::Laser ? m_shown.charge : 0.0f;
                const float rest = rune == Rune::Lightning ? m_shown.lightningRest : rune == Rune::Laser ? m_shown.cooling : m_shown.runeRest;
                const float beat = out ? 0.5f + 0.5f * std::sin(m_time * 9) : m_shown.runeAtWork ? 0.5f + 0.5f * std::sin(m_time * 7) : charge > 0 ? 0.5f + 0.5f * std::sin(m_time * (14 + 30 * charge)) : 0.0f;
                const Color color = rest > 0 ? idle : mix(colorOf(rune), kWhite, out ? 0.0f : 0.4f * beat);
                if (rest <= 0 && !wait) art.disc(x, y, 28 + 5 * beat, fade(color, 0.2f + 0.2f * beat));
                draw(rune, x, y, 1 + 0.25f * (bomb >= 0 ? std::max(m_bombFlash[bomb], m_runeFlash) : m_runeFlash), color);
                if (wait) art.arc(x, y, 27, m_time * 200, 90, 3, kSoft);
                else if (charge > 0) art.arc(x, y, 29, -90, 360 * charge, 3.5f, color);
                else if (rest > 0) art.arc(x, y, 27, -90, 360 * (1 - rest), 3, kSoft);
                keyOf(RadioMap::UseRune, x);
                art.text(out ? L"DETONATE" : wait || rest > 0 ? L"WAIT" : m_shown.runeAtWork ? L"LET GO" : runeInfo(rune).name, x, 98, 14, wait || rest > 0 ? kSoft : kWhite, StringAlignmentCenter, true);
                if (all.size() > 1) { // the others
                    for (size_t i = 0; i < all.size(); ++i) {
                        const float place = kFirst + i * kStep;
                        if (all[i] == rune) art.box(place - 16, y - 16, 32, 32, 8, fade(kWhite, 0.18f));
                        draw(all[i], place, y, 0.55f, all[i] == rune ? colorOf(all[i]) : fade(colorOf(all[i]), 0.6f));
                    }
                    const std::wstring key = m_shown.input != HudData::Input::Radio ? m_shown.names[RadioMap::NextRune] : L"";
                    art.text(key.empty() ? L"Next power" : key + L"   Next power", kFirst + (all.size() - 1) * kStep / 2, 98, 13, kSoft, StringAlignmentCenter, true);
                }
            }
            if (m_shown.armed) { // the laser: an eye that opens
                const float x = w - 54;
                constexpr float y = 46;
                const float charge = m_shown.charge, rest = m_shown.cooling;
                const Color color = rest > 0 ? idle : mix(kAccent, Color(255, 255, 82, 64), std::min(1.0f, charge * 1.5f));
                if (rest <= 0) art.disc(x, y, 28 + 5 * charge, fade(color, 0.2f));
                art.arc(x, y, 19, 0, 360, 3.5f, color);
                art.disc(x, y, 7 + 5 * charge, color);
                if (charge > 0) art.arc(x, y, 27, -90, 360 * charge, 3.5f, color);
                if (rest > 0) art.arc(x, y, 27, -90, 360 * (1 - rest), 3, kSoft);
                keyOf(RadioMap::Laser, x);
                art.text(m_shown.shot, x, 98, 13, rest > 0 ? kSoft : kWhite, StringAlignmentCenter, true);
            }
        }); }));
    }

    if (m_warning > 0.01f) { // bottom centre, only when something is wrong
        constexpr float w = 440, h = 92;
        const float slide = std::pow(1 - m_warning, 2.0f) * 150 * scale;
        Key key;
        key.add(scale).add(m_lost).add(m_shown.struck).steps(m_shown.stunned, 60).add(frames(60));
        out.push_back(keep(Warning, key.value, (width - w * scale) / 2, height - (h + 60) * scale + slide, [&] { return block(w, h, scale, 0, 0, [&](Graphics& g, const Artist& art) {
            const float beat = 0.5f + 0.5f * std::sin(m_time * 12);
            const Color color = m_lost ? mix(Color(255, 255, 92, 72), Color(255, 255, 190, 90), beat) : Color(255, 255, 208, 110);
            const PointF sign[] = { { 48, 20 }, { 22, 66 }, { 74, 66 } };
            art.polygon(sign, 3, fade(color, 0.3f));
            Pen edge(color, 4);
            edge.SetLineJoin(LineJoinRound);
            g.DrawPolygon(&edge, sign, 3);
            art.line(48, 36, 48, 50, 4, color);
            art.disc(48, 58, 2.6f, color);
            if (m_lost) {
                art.text(m_shown.struck ? L"HIT!  CONTROL LOST" : L"CRASH!  CONTROL LOST", 96, 33, 24, kWhite, StringAlignmentNear, true);
                art.box(96, 58, 316, 12, 6, kGroove);
                const float back = std::clamp(1 - m_shown.stunned / m_worst, 0.0f, 1.0f);
                if (back > 0.03f) art.box(96, 58, std::max(12.0f, 316 * back), 12, 6, mix(color, Color(255, 130, 230, 150), back));
            } else {
                art.text(L"RANGE LIMIT", 96, 33, 24, kWhite, StringAlignmentNear, true);
                art.text(L"The world isn't loaded further away", 96, 62, 17, kSoft, StringAlignmentNear);
            }
        }); }));
    }
    return out;
}

std::shared_ptr<const HudPainter::Blocks> HudPainter::show(const HudData& data, int screenWidth, int screenHeight) {
    std::scoped_lock lock(m_mutex);
    const auto now = Clock::now();
    if (now - std::exchange(m_shown, now) > std::chrono::milliseconds(500)) { // it was away
        m_painted = nullptr;
        m_afresh = true;
    }
    if (!std::exchange(m_running, true)) std::thread(&HudPainter::run, this).detach(); // for as long as the game runs
    m_data = data;
    m_width = screenWidth;
    m_height = screenHeight;
    m_asked = true;
    m_wake.notify_one();
    return m_painted;
}

void HudPainter::run() {
    Hud hud;
    Clock::time_point last = Clock::now();
    std::unique_lock lock(m_mutex);
    for (;;) {
        m_wake.wait(lock, [&] { return m_asked; });
        m_asked = false;
        if (std::exchange(m_afresh, false)) {
            hud.reset();
            last = Clock::now();
        }
        const HudData data = m_data;
        const int width = m_width, height = m_height;
        lock.unlock();
        const auto now = Clock::now();
        hud.update(data, std::chrono::duration<float>(now - std::exchange(last, now)).count());
        std::shared_ptr<const Blocks> painted;
        {
            TIMED("hud thread");
            painted = std::make_shared<const Blocks>(hud.paint(width, height));
        }
        lock.lock();
        if (!m_afresh) m_painted = std::move(painted);
    }
}

Placed paintAim(const AimData& aim, int screenWidth, int screenHeight) {
    if (!startGdiplus() || aim.target.z < 0.1f) return {};
    const float scale = screenHeight / 1080.0f, zoom = screenHeight * 0.5f / std::tan(aim.fieldOfView * 0.5f);
    const auto place = [&](const Vec3& p) { return PointF(screenWidth * 0.5f + p.x / p.z * zoom, screenHeight * 0.5f - p.y / p.z * zoom); };
    const PointF target = place(aim.target);
    constexpr float kHalf = 62; // of the sight, at 1080p
    const bool line = aim.charge > 0 && aim.muzzle.z > 0.05f; // the red light a Guardian aims with
    const PointF from = line ? place(aim.muzzle) : target;
    const float left = std::max(0.0f, std::min(target.X - kHalf * scale, from.X - 6 * scale)), top = std::max(0.0f, std::min(target.Y - kHalf * scale, from.Y - 6 * scale));
    const float right = std::min(static_cast<float>(screenWidth), std::max(target.X + kHalf * scale, from.X + 6 * scale));
    const float bottom = std::min(static_cast<float>(screenHeight), std::max(target.Y + (kHalf + 8) * scale, from.Y + 6 * scale));
    if (right - left < 4 || bottom - top < 4) return {};
    const float x = (target.X - std::floor(left)) / scale, y = (target.Y - std::floor(top)) / scale;
    static Placed kept; // it often stays the same
    static uint64_t keptKey = 0;
    Key key;
    key.steps(x, scale * 4).steps(y, scale * 4).add(scale).steps(aim.charge, 200).steps(aim.cooling, 200).add(static_cast<int>(aim.distance + 0.5f)).steps(right - left, 1).steps(bottom - top, 1);
    if (!line && keptKey == key.value) {
        kept.x = static_cast<int>(std::floor(left));
        kept.y = static_cast<int>(std::floor(top));
        return kept;
    }
    Placed out = canvas((right - left) / scale, (bottom - top) / scale, scale, std::floor(left), std::floor(top), [&](Graphics&, const Artist& art) {
        const Color hot(255, 255, 62, 48), cold(150, 210, 220, 228);
        const Color color = aim.cooling > 0 ? cold : aim.charge > 0 ? mix(kAccent, hot, std::min(1.0f, aim.charge * 2)) : kAccent;
        if (line) {
            const float fx = (from.X - std::floor(left)) / scale, fy = (from.Y - std::floor(top)) / scale;
            art.line(fx, fy, x, y, 7, fade(hot, 0.16f + 0.2f * aim.charge));
            art.line(fx, fy, x, y, 2.2f, fade(hot, 0.55f + 0.45f * aim.charge));
        }
        // Three marks around the point, that turn and close in while it charges
        const float away = 34 - 16 * aim.charge + 8 * aim.cooling, turn = aim.charge * 2.1f;
        for (int i = 0; i < 3; ++i) {
            const float a = -kPi / 2 + i * 2 * kPi / 3 + turn, c = std::cos(a), s = std::sin(a);
            const PointF mark[] = { { x + c * away, y + s * away }, { x + c * (away + 13) - s * 7, y + s * (away + 13) + c * 7 }, { x + c * (away + 13) + s * 7, y + s * (away + 13) - c * 7 } };
            const PointF dark[] = { { x + c * (away - 3), y + s * (away - 3) }, { x + c * (away + 15) - s * 10, y + s * (away + 15) + c * 10 }, { x + c * (away + 15) + s * 10, y + s * (away + 15) - c * 10 } };
            art.polygon(dark, 3, Color(90, 8, 14, 20));
            art.polygon(mark, 3, color);
        }
        art.disc(x, y, 5, Color(110, 8, 14, 20));
        art.disc(x, y, 3 + 2.5f * aim.charge, color);
        if (aim.distance > 0) {
            const std::wstring text = std::to_wstring(static_cast<int>(aim.distance + 0.5f)) + L" m";
            art.text(text, x + 1, y + 59, 14, Color(160, 8, 14, 20), StringAlignmentCenter, true);
            art.text(text, x, y + 58, 14, kWhite, StringAlignmentCenter, true);
        }
    });
    if (!line) {
        out.panel.version = newVersion();
        kept = out;
        keptKey = key.value;
    }
    return out;
}

Placed paintLock(const LockData& lock, int screenWidth, int screenHeight) {
    if (!startGdiplus() || lock.at.z < 0.3f || lock.share <= 0) return {};
    const float scale = screenHeight / 1080.0f, zoom = 540 / std::tan(lock.fieldOfView * 0.5f); // at 1080p
    const float around = std::clamp(lock.size / lock.at.z * zoom, 26.0f, 260.0f) + 60 * (1 - lock.share), half = around + 44;
    const float x = screenWidth * 0.5f + lock.at.x / lock.at.z * zoom * scale, y = screenHeight * 0.5f - lock.at.y / lock.at.z * zoom * scale;
    if (!(x > half * scale && x < screenWidth - half * scale && y > half * scale && y < screenHeight - half * scale)) return {}; // it is still turning to it
    return canvas(half * 2, half * 2, scale, x - half * scale, y - half * scale, [&](Graphics&, const Artist& art) {
        const Color gold = fade(Color(255, static_cast<BYTE>(lock.tint.x), static_cast<BYTE>(lock.tint.y), static_cast<BYTE>(lock.tint.z)), lock.share), dark = fade(Color(120, 8, 14, 20), lock.share);
        const float arm = std::clamp(around * 0.35f, 12.0f, 30.0f);
        for (int i = 0; i < 4; ++i) { // the corners of a square
            const float sx = i & 1 ? 1.0f : -1.0f, sy = i & 2 ? 1.0f : -1.0f, cx = half + sx * around, cy = half + sy * around;
            for (const auto& [width, color] : { std::pair{ 8.0f, dark }, std::pair{ 4.0f, gold } }) {
                art.line(cx, cy, cx - sx * arm, cy, width, color);
                art.line(cx, cy, cx, cy - sy * arm, width, color);
            }
        }
        const std::wstring text = std::to_wstring(static_cast<int>(lock.distance + 0.5f)) + L" m";
        art.text(text, half + 1, half - around - 21, 17, dark, StringAlignmentCenter, true);
        art.text(text, half, half - around - 22, 17, gold, StringAlignmentCenter, true);
    });
}

Placed paintRecording(int seconds, int screenWidth, int screenHeight) {
    if (!startGdiplus()) return {};
    const float scale = std::min(screenHeight, screenWidth * 9 / 16) / 1080.0f;
    return block(174, 46, scale, kMargin * scale, 128 * scale, [&](Graphics&, const Artist& art) {
        art.disc(28, 23, 8, Color(255, 255, 72, 60));
        wchar_t text[32];
        swprintf_s(text, L"REC %d:%02d", seconds / 60, seconds % 60);
        art.text(text, 48, 22, 20, kWhite, StringAlignmentNear, true);
    });
}
