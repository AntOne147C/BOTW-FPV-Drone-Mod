#include "hud.h"

#include <windows.h>
#include <objidl.h>

#include <algorithm>
#include <cmath>
#include <string>
namespace Gdiplus { using std::max; using std::min; } // its headers expect the macros
#include <gdiplus.h>

using namespace Gdiplus;

namespace {
constexpr float kPi = 3.14159265f;
constexpr float kMargin = 36; // at 1080p, like every size here; everything is scaled from there

const Color kWhite(255, 244, 248, 250), kSoft(255, 206, 216, 223), kAccent(255, 98, 214, 238), kGroove(70, 255, 255, 255);

bool startGdiplus() {
    static const bool started = [] {
        ULONG_PTR token = 0;
        const GdiplusStartupInput input;
        return GdiplusStartup(&token, &input, nullptr) == Ok; // for as long as the game runs
    }();
    return started;
}

float fraction(float v) { return v - std::floor(v); }
// Always the same "random" number 0..1 for the same index
float scatter(int index, float salt) { return fraction(std::sin(index * 12.9898f + salt) * 43758.547f); }
float toward(float dt, float seconds) { return 1 - std::exp(-dt / seconds); }
float wrap(float angle) { return std::remainder(angle, 2 * kPi); }
Color fade(const Color& c, float alpha) { return Color(static_cast<BYTE>(c.GetA() * std::clamp(alpha, 0.0f, 1.0f)), c.GetR(), c.GetG(), c.GetB()); }
Color mix(const Color& a, const Color& b, float t) {
    const auto channel = [t](BYTE x, BYTE y) { return static_cast<BYTE>(x + (y - x) * t); };
    return Color(channel(a.GetA(), b.GetA()), channel(a.GetR(), b.GetR()), channel(a.GetG(), b.GetG()), channel(a.GetB(), b.GetB()));
}

// From calm to extreme
Color heat(float t) {
    const Color middle(255, 255, 216, 120), hot(255, 255, 122, 72);
    t = std::clamp(t, 0.0f, 1.0f);
    return t < 0.6f ? mix(kAccent, middle, t / 0.6f) : mix(middle, hot, (t - 0.6f) / 0.4f);
}

struct Artist {
    Graphics& g;

    void text(const std::wstring& value, float x, float y, float size, const Color& color, StringAlignment align = StringAlignmentCenter, bool bold = false) const {
        static const FontFamily family(L"Segoe UI");
        const Font font(&family, size, bold ? FontStyleBold : FontStyleRegular, UnitPixel);
        StringFormat format;
        format.SetAlignment(align);
        format.SetLineAlignment(StringAlignmentCenter);
        format.SetFormatFlags(StringFormatFlagsNoWrap | StringFormatFlagsNoClip);
        const SolidBrush brush(color);
        g.DrawString(value.c_str(), -1, &font, PointF(x, y), &format, &brush);
    }
    void line(float x1, float y1, float x2, float y2, float width, const Color& color) const {
        Pen pen(color, width);
        pen.SetLineCap(LineCapRound, LineCapRound, DashCapRound);
        g.DrawLine(&pen, x1, y1, x2, y2);
    }
    void disc(float x, float y, float radius, const Color& color) const {
        const SolidBrush brush(color);
        g.FillEllipse(&brush, x - radius, y - radius, radius * 2, radius * 2);
    }
    void arc(float x, float y, float radius, float from, float sweep, float width, const Color& color) const {
        Pen pen(color, width);
        pen.SetLineCap(LineCapRound, LineCapRound, DashCapRound);
        g.DrawArc(&pen, x - radius, y - radius, radius * 2, radius * 2, from, sweep);
    }
    void box(float x, float y, float w, float h, float r, const Color& color) const { // round corners
        r = std::min({ r, w / 2, h / 2 });
        GraphicsPath path;
        path.AddArc(x, y, r * 2, r * 2, 180, 90);
        path.AddArc(x + w - r * 2, y, r * 2, r * 2, 270, 90);
        path.AddArc(x + w - r * 2, y + h - r * 2, r * 2, r * 2, 0, 90);
        path.AddArc(x, y + h - r * 2, r * 2, r * 2, 90, 90);
        path.CloseFigure();
        const SolidBrush brush(color);
        g.FillPath(&brush, &path);
    }
    // From above, nose up. `turned` = its propellers, 0 = none drawn
    void drone(float x, float y, float size, Model model, float turned) const {
        const bool ducts = model == Model::TinyWhoop || model == Model::Cinewhoop;
        for (int i = 0; i < 4; ++i) {
            const float ax = x + (i & 1 ? 12.0f : -12.0f) * size, ay = y + (i & 2 ? 11.0f : -11.0f) * size, r = (ducts ? 8 : 6) * size;
            line(x, y, ax, ay, (model == Model::LongRange ? 5 : 4) * size, kWhite);
            disc(ax, ay, r, Color(255, 30, 40, 50));
            arc(ax, ay, r, 0, 360, (ducts ? 3 : 2) * size, kWhite);
            if (turned != 0) {
                const float a = i & 1 ? turned : -turned;
                line(ax - std::cos(a) * r * 0.7f, ay - std::sin(a) * r * 0.7f, ax + std::cos(a) * r * 0.7f, ay + std::sin(a) * r * 0.7f, 1.8f * size, kAccent);
            }
        }
        const PointF nose[] = { { x, y - 19 * size }, { x - 5 * size, y - 9 * size }, { x + 5 * size, y - 9 * size } };
        polygon(nose, 3, Color(255, 255, 112, 84));
    }
    void polygon(const PointF* points, int count, const Color& color) const {
        const SolidBrush brush(color);
        g.FillPolygon(&brush, points, count);
    }

    void sun(float x, float y, float radius, float time) const {
        for (int i = 0; i < 8; ++i) {
            const float a = i * kPi / 4 + time * 0.5f;
            const float reach = radius * (1.65f + 0.12f * std::sin(time * 3 + i * 1.7f));
            line(x + std::cos(a) * radius * 1.3f, y + std::sin(a) * radius * 1.3f, x + std::cos(a) * reach, y + std::sin(a) * reach, radius * 0.16f, Color(255, 255, 205, 80));
        }
        disc(x, y, radius * 1.12f, Color(70, 255, 220, 110));
        disc(x, y, radius, Color(255, 255, 212, 92));
    }
    void cloud(float x, float y, float size, const Color& color) const {
        const SolidBrush brush(color);
        GraphicsPath path(FillModeWinding);
        path.AddEllipse(x - size, y - size * 0.35f, size * 0.95f, size * 0.85f);
        path.AddEllipse(x - size * 0.55f, y - size * 0.8f, size * 1.05f, size * 1.05f);
        path.AddEllipse(x, y - size * 0.45f, size, size * 0.95f);
        path.AddRectangle(RectF(x - size * 0.55f, y, size * 1.1f, size * 0.5f));
        g.FillPath(&brush, &path);
    }
    void drops(float x, float y, int count, float time, bool heavy) const {
        for (int i = 0; i < count; ++i) {
            const float way = fraction(scatter(i, 1) + time * (heavy ? 1.9f : 1.3f));
            const float px = x - 34 + 68 * (i + 0.5f) / count - way * 8;
            const float py = y + way * 36;
            line(px, py, px - 2.5f, py + (heavy ? 11 : 8), heavy ? 3.0f : 2.4f, fade(Color(255, 112, 190, 255), std::sin(way * kPi) * 1.4f));
        }
    }
    void flakes(float x, float y, int count, float time) const {
        for (int i = 0; i < count; ++i) {
            const float way = fraction(scatter(i, 5) + time * (0.28f + 0.12f * scatter(i, 9)));
            const float px = x - 32 + 64 * (i + 0.5f) / count + std::sin(time * 1.8f + i * 2.1f) * 4;
            const float py = y + way * 40;
            for (int arm = 0; arm < 3; ++arm) {
                const float a = arm * kPi / 3 + time * 0.8f + i;
                line(px - std::cos(a) * 4.5f, py - std::sin(a) * 4.5f, px + std::cos(a) * 4.5f, py + std::sin(a) * 4.5f, 1.8f, fade(kWhite, std::sin(way * kPi) * 1.5f));
            }
        }
    }
    // Two quick flashes every few seconds
    static float lightning(float time) {
        const float beat = fraction(time / 2.6f) * 2.6f;
        return beat < 0.12f ? 1.0f : beat > 0.2f && beat < 0.5f ? 1 - (beat - 0.2f) / 0.3f : 0.0f;
    }
    void bolt(float x, float y, float strength) const {
        const PointF shape[] = { { x + 5, y }, { x - 11, y + 21 }, { x - 1, y + 21 }, { x - 7, y + 41 }, { x + 13, y + 15 }, { x + 3, y + 15 }, { x + 11, y } };
        polygon(shape, static_cast<int>(std::size(shape)), mix(Color(120, 255, 200, 60), Color(255, 255, 240, 150), strength));
    }

    void weather(Weather kind, float x, float y, float time) const {
        const float bob = std::sin(time * 1.1f) * 2.5f;
        const Color light(255, 226, 234, 240), grey(255, 160, 174, 186), dark(255, 112, 126, 142);
        switch (kind) {
            case Weather::BlueSky: sun(x, y, 25, time); break;
            case Weather::Cloudy:
                cloud(x + 14 - bob * 2, y - 8, 30, grey);
                cloud(x - 6 + bob * 2, y + 4, 36, light);
                break;
            case Weather::Rain: drops(x, y + 10, 5, time, false); cloud(x + bob, y - 12, 38, light); break;
            case Weather::HeavyRain: drops(x, y + 10, 8, time, true); cloud(x + bob, y - 12, 40, grey); break;
            case Weather::Snow: flakes(x, y + 8, 4, time); cloud(x + bob, y - 12, 38, light); break;
            case Weather::HeavySnow: flakes(x, y + 8, 7, time * 1.6f); cloud(x + bob, y - 12, 40, grey); break;
            case Weather::Storm:
            case Weather::StormRain: {
                const float flash = lightning(time);
                if (kind == Weather::StormRain) drops(x, y + 10, 7, time, true);
                bolt(x, y + 4, flash);
                cloud(x + bob, y - 12, 40, mix(dark, kWhite, flash * 0.7f));
                break;
            }
            case Weather::SunnyRain:
                sun(x + 18, y - 16, 17, time);
                drops(x - 6, y + 14, 5, time, false);
                cloud(x - 8 + bob, y - 4, 32, light);
                break;
            case Weather::Count: break;
        }
    }
};

const wchar_t* windName(float speed, float angle) {
    if (speed * 3.6f < 2) return L"CALM";
    const float a = std::fabs(angle);
    return a < kPi / 4 ? L"TAILWIND" : a > kPi * 3 / 4 ? L"HEADWIND" : angle > 0 ? L"FROM LEFT" : L"FROM RIGHT";
}

// A see-through picture, `w` x `h`, painted by `draw`.
template <class Draw>
Placed canvas(float w, float h, float scale, float x, float y, Draw draw) {
    Placed out;
    out.x = static_cast<int>(x);
    out.y = static_cast<int>(y);
    Panel& panel = out.panel;
    panel.width = static_cast<int>(w * scale);
    panel.height = static_cast<int>(h * scale);
    panel.pixels.assign(static_cast<size_t>(panel.width) * panel.height, 0);
    Bitmap bitmap(panel.width, panel.height, panel.width * 4, PixelFormat32bppARGB, reinterpret_cast<BYTE*>(panel.pixels.data()));
    Graphics g(&bitmap);
    g.SetSmoothingMode(SmoothingModeAntiAlias);
    g.SetTextRenderingHint(TextRenderingHintAntiAlias);
    g.SetPixelOffsetMode(PixelOffsetModeHalf);
    g.ScaleTransform(scale, scale);
    const Artist art{ g };
    draw(g, art);
    g.Flush(FlushIntentionSync);
    return out;
}
// The same on a dark plate: one block of the display
template <class Draw>
Placed block(float w, float h, float scale, float x, float y, Draw draw) {
    return canvas(w, h, scale, x, y, [&](Graphics& g, const Artist& art) {
        art.box(1, 1, w - 2, h - 2, std::min(24.0f, h / 2 - 1), Color(165, 12, 17, 23));
        draw(g, art);
    });
}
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
    const bool changed[4] = { data.model != m_shown.model, data.acro != m_shown.acro, data.realistic != m_shown.realistic, data.chase != m_shown.chase || data.cameraTilt != m_shown.cameraTilt };
    for (int i = 0; i < 4; ++i) {
        m_flash[i] = changed[i] ? 1.0f : std::max(0.0f, m_flash[i] - dt / 1.2f);
    }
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

std::vector<Placed> Hud::paint(int screenWidth, int screenHeight) const {
    std::vector<Placed> out;
    if (!startGdiplus()) {
        return out;
    }
    const float scale = std::clamp(std::min(screenHeight, screenWidth * 9 / 16) / 1080.0f, 0.4f, 3.0f);
    const float width = static_cast<float>(screenWidth), height = static_cast<float>(screenHeight), margin = kMargin * scale;
    const float hidden = std::pow(1 - m_appear, 3.0f) * scale; // blocks come from their edge of the screen
    wchar_t number[32];

    { // speed and power, bottom left
        constexpr float w = 236, h = 196;
        out.push_back(block(w, h, scale, margin - hidden * 300, height - margin - h * scale, [&](Graphics&, const Artist& art) {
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
        }));
    }

    { // altitude, in the middle of the right side: a ladder that scrolls behind a fixed mark
        constexpr float w = 178, h = 236;
        out.push_back(block(w, h, scale, width - margin - w * scale + hidden * 300, (height - h * scale) * 0.46f, [&](Graphics& g, const Artist& art) {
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
        }));
    }

    { // weather and wind, top right
        constexpr float w = 322, h = 196;
        out.push_back(block(w, h, scale, width - margin - w * scale, margin - hidden * 260, [&](Graphics& g, const Artist& art) {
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
        }));
    }

    { // the drone and how it is set, top centre
        constexpr float w = 706, h = 62;
        out.push_back(block(w, h, scale, (width - w * scale) / 2, 24 * scale - hidden * 120, [&](Graphics&, const Artist& art) {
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
            badge(418, 152, m_shown.realistic ? L"REAL CRASHES" : L"SOFT CRASHES", m_shown.realistic ? orange : green, lit(2));
            const std::wstring tilt = L"FPV " + std::to_wstring(m_shown.cameraTilt) + static_cast<wchar_t>(0xB0); // degree sign
            badge(578, 110, m_shown.chase ? L"3RD" : tilt.c_str(), violet, lit(3));
        }));
    }

    { // the two bombs and the laser, next to the speed: the game has its map on the other side
        const float w = m_shown.laser ? 308.0f : 214.0f;
        constexpr float h = 122;
        out.push_back(block(w, h, scale, margin + (236 + 14) * scale - hidden * 550, height - margin - h * scale, [&](Graphics& g, const Artist& art) {
            const wchar_t* const keys[][2] = { { L"L", L"R" }, { L"1", L"2" }, { L"", L"" } };
            for (int i = 0; i < 2; ++i) {
                const float x = 60 + 94.0f * i, y = 46;
                const BombState state = m_shown.bombs[i];
                const float beat = 0.5f + 0.5f * std::sin(m_time * 9);
                const Color color = state == BombState::Out ? mix(Color(255, 255, 176, 96), Color(255, 255, 92, 72), beat)
                    : state == BombState::Ready ? kAccent : Color(110, 206, 216, 223);
                const float size = 19 * (1 + 0.25f * m_bombFlash[i]);
                if (state != BombState::Recharging) art.disc(x, y, size + 9 + (state == BombState::Out ? 4 * beat : 0), fade(color, 0.2f));
                if (i == 0) {
                    art.disc(x, y, size, fade(color, 0.35f));
                    art.arc(x, y, size, 0, 360, 3.5f, color);
                } else {
                    art.box(x - size * 0.9f, y - size * 0.9f, size * 1.8f, size * 1.8f, 5, fade(color, 0.35f));
                    Pen edge(color, 3.5f);
                    edge.SetLineJoin(LineJoinRound);
                    g.DrawRectangle(&edge, x - size * 0.9f, y - size * 0.9f, size * 1.8f, size * 1.8f);
                }
                art.disc(x, y, 5, color);
                if (state == BombState::Recharging) art.arc(x, y, size + 8, m_time * 200, 90, 3, kSoft);
                const std::wstring key = keys[static_cast<int>(m_shown.input)][i];
                const wchar_t* word = state == BombState::Out ? L"DETONATE" : state == BombState::Ready ? L"DROP" : L"WAIT";
                if (!key.empty()) art.text(key, x - 27, 22, 15, kSoft, StringAlignmentCenter, true);
                art.text(word, x, 98, 14, state == BombState::Recharging ? kSoft : kWhite, StringAlignmentCenter, true);
            }
            if (m_shown.laser) { // an eye that opens
                constexpr float x = 248, y = 46;
                const float charge = m_shown.charge, rest = m_shown.cooling;
                const Color color = rest > 0 ? Color(110, 206, 216, 223) : mix(kAccent, Color(255, 255, 82, 64), std::min(1.0f, charge * 1.5f));
                if (rest <= 0) art.disc(x, y, 28 + 5 * charge, fade(color, 0.2f));
                art.arc(x, y, 19, 0, 360, 3.5f, color);
                art.disc(x, y, 7 + 5 * charge, color);
                if (charge > 0) art.arc(x, y, 27, -90, 360 * charge, 3.5f, color);
                if (rest > 0) art.arc(x, y, 27, -90, 360 * (1 - rest), 3, kSoft);
                const wchar_t* const triggers[] = { L"ZR", L"SPACE", L"" };
                art.text(triggers[static_cast<int>(m_shown.input)], x + (m_shown.input == HudData::Input::Keyboard ? 0.0f : -30.0f),
                    m_shown.input == HudData::Input::Keyboard ? 12.0f : 22.0f, m_shown.input == HudData::Input::Keyboard ? 12.0f : 15.0f, kSoft, StringAlignmentCenter, true);
                art.text(L"LASER", x, 98, 14, rest > 0 ? kSoft : kWhite, StringAlignmentCenter, true);
            }
        }));
    }

    if (m_warning > 0.01f) { // bottom centre, only when something is wrong
        constexpr float w = 440, h = 92;
        const float slide = std::pow(1 - m_warning, 2.0f) * 150 * scale;
        out.push_back(block(w, h, scale, (width - w * scale) / 2, height - (h + 60) * scale + slide, [&](Graphics& g, const Artist& art) {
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
        }));
    }
    return out;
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
    return canvas((right - left) / scale, (bottom - top) / scale, scale, std::floor(left), std::floor(top), [&](Graphics&, const Artist& art) {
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
