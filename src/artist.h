#pragma once
// To paint with GDI+: the flight display, and the page of the buttons and keys. Only for the .cpp files that paint.
#include <windows.h>
#include <objidl.h>

#include <algorithm>
#include <cmath>
#include <string>
namespace Gdiplus { using std::max; using std::min; } // its headers expect the macros
#include <gdiplus.h>

#include "airframe.h"
#include "panel.h"
#include "weather.h"

namespace artist {
using namespace Gdiplus;

constexpr float kPi = 3.14159265f;

inline const Color kWhite(255, 244, 248, 250), kSoft(255, 206, 216, 223), kAccent(255, 98, 214, 238), kGroove(70, 255, 255, 255);

inline bool startGdiplus() {
    static const bool started = [] {
        ULONG_PTR token = 0;
        const GdiplusStartupInput input;
        return GdiplusStartup(&token, &input, nullptr) == Ok; // for as long as the game runs
    }();
    return started;
}

inline float fraction(float v) { return v - std::floor(v); }
// Always the same "random" number 0..1 for the same index
inline float scatter(int index, float salt) { return fraction(std::sin(index * 12.9898f + salt) * 43758.547f); }
inline float toward(float dt, float seconds) { return 1 - std::exp(-dt / seconds); }
inline float wrap(float angle) { return std::remainder(angle, 2 * kPi); }
inline Color fade(const Color& c, float alpha) { return Color(static_cast<BYTE>(c.GetA() * std::clamp(alpha, 0.0f, 1.0f)), c.GetR(), c.GetG(), c.GetB()); }
inline Color mix(const Color& a, const Color& b, float t) {
    const auto channel = [t](BYTE x, BYTE y) { return static_cast<BYTE>(x + (y - x) * t); };
    return Color(channel(a.GetA(), b.GetA()), channel(a.GetR(), b.GetR()), channel(a.GetG(), b.GetG()), channel(a.GetB(), b.GetB()));
}

// From calm to extreme
inline Color heat(float t) {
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
    // On several lines, from the top left corner of this place
    void paragraph(const std::wstring& value, float x, float y, float w, float h, float size, const Color& color) const {
        static const FontFamily family(L"Segoe UI");
        const Font font(&family, size, FontStyleRegular, UnitPixel);
        const SolidBrush brush(color);
        g.DrawString(value.c_str(), -1, &font, RectF(x, y, w, h), nullptr, &brush);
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

// Everything a block shows, as one number: the same number, the same picture
struct Key {
    uint64_t value = 1469598103934665603ull;
    template <class T> Key& add(const T& one) {
        const auto* bytes = reinterpret_cast<const unsigned char*>(&one);
        for (size_t i = 0; i < sizeof one; ++i) value = (value ^ bytes[i]) * 1099511628211ull;
        return *this;
    }
    Key& add(const std::wstring& text) {
        for (const wchar_t c : text) add(c);
        return add(L'\0');
    }
    Key& steps(float v, float perUnit) { return add(static_cast<int>(std::lround(v * perUnit))); } // smaller changes can't be seen
};
}
using namespace artist;
