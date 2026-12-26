#include "key_map.h"

#include <array>

#include "artist.h"

namespace {
constexpr float kWidth = 1680, kHeight = 948, kTop = 92, kBottom = 792; // at 1080p. The list and the picture are between both
constexpr float kLeft = 640, kRight = 1650, kMiddle = (kLeft + kRight) / 2;
const Color kDark(255, 12, 17, 23), kPlate(255, 24, 30, 38), kIdle(255, 66, 78, 92), kBody(255, 40, 48, 58);

const wchar_t* const kGroups[] = { L"FLIGHT", L"CAMERA", L"WEAPONS AND POWERS", L"WORLD", L"FLYING KEYS" };
const wchar_t* const kShort[Controls::kActions] = { L"Land", L"Angle / Acro", L"Recover", L"View", L"Use power", L"Next power", L"Tilt up", L"Tilt down", L"Record", L"Laser", L"Ammunition", L"Lock on", L"Magnet", L"Interact", L"Map" };
Color tint(KeyMap::Group group) {
    switch (group) {
        case KeyMap::Group::Flight: return Color(255, 98, 214, 238);
        case KeyMap::Group::Camera: return Color(255, 190, 160, 255);
        case KeyMap::Group::Weapons: return Color(255, 255, 150, 96);
        case KeyMap::Group::World: return Color(255, 130, 230, 150);
        default: return Color(255, 255, 216, 120);
    }
}

// How a button, a key or a switch looks: free, used, the one of the selected line, pressed
struct Look { Color fill, text; bool halo; };
struct Painter {
    const KeyMap& map;
    const Artist& art;

    int selected() const { return map.rows.empty() ? KeyMap::kReset : map.rows[map.selected].binding; }
    Look lookOf(int binding, bool pressed) const {
        const bool chosen = binding >= 0 && binding == selected();
        if (pressed) return { kWhite, kDark, chosen };
        if (binding < 0) return { kIdle, kSoft, false };
        const Color color = tint(KeyMap::groupOf(binding));
        return chosen ? Look{ color, kDark, true } : Look{ mix(kIdle, color, 0.42f), kWhite, false };
    }
    void chip(float x, float y, float w, float h, const std::wstring& text, float size, const Look& look) const {
        if (look.halo) art.box(x - 5, y - 5, w + 10, h + 10, 12, fade(look.fill, 0.35f));
        art.box(x, y, w, h, 8, look.fill);
        art.text(text, x + w / 2, y + h / 2 - 1, size, look.text, StringAlignmentCenter, true);
    }

    void frame() const {
        art.box(0, 0, kWidth, kHeight, 26, Color(253, 14, 18, 24));
        art.text(L"Buttons and keys", 40, 46, 36, kAccent, StringAlignmentNear, true);
        const wchar_t* const names[] = { L"Pad", L"Keyboard", L"FPV radio" };
        art.text(L"\u25C2", kLeft + 12, 45, 26, kSoft);
        for (int i = 0; i < 3; ++i) {
            const bool on = i == static_cast<int>(map.device);
            const float x = kLeft + 34 + i * 216.0f;
            art.box(x, 22, 206, 48, 16, on ? kAccent : kPlate);
            art.text(names[i], x + 103, 45, 22, on ? kDark : kSoft, StringAlignmentCenter, true);
            if (i == 2) art.disc(x + 26, 46, 6, map.radio.connected ? Color(255, 96, 220, 120) : kIdle);
        }
        art.text(L"\u25B8", kLeft + 34 + 3 * 216 + 12, 45, 26, kSoft);
        art.box(kLeft, kTop, kRight - kLeft, kBottom - kTop, 18, kPlate);
    }

    void list() const {
        int lines = 0;
        KeyMap::Group last = KeyMap::Group::Count;
        for (const KeyMap::Row& row : map.rows) {
            const bool alone = row.binding < 0;
            lines += alone || row.group != last ? 2 : 1;
            last = alone ? KeyMap::Group::Count : row.group;
        }
        const float h = std::clamp((kBottom - kTop) / std::max(1, lines), 31.0f, 40.0f);
        const float size = h * 0.54f;
        // Too long for the page: it scrolls, with the selected line near the middle
        const float whole = h * lines, room = kBottom - kTop, asked = kTop + room / 2 - place(h, map.selected);
        const float shift = whole > room ? std::clamp(asked, room - whole, 0.0f) : 0;
        art.g.SetClip(RectF(0, kTop - 2, kLeft, room + 4));
        float y = kTop + shift;
        last = KeyMap::Group::Count;
        for (size_t i = 0; i < map.rows.size(); ++i) {
            const KeyMap::Row& row = map.rows[i];
            const bool alone = row.binding < 0, on = static_cast<int>(i) == map.selected;
            if (alone) y += h * (i > 0 && map.rows[i - 1].binding >= 0 ? 0.6f : 0);
            else if (row.group != last) {
                art.text(kGroups[static_cast<int>(row.group)], 40, y + h * 0.56f, h * 0.38f, tint(row.group), StringAlignmentNear, true);
                y += h;
            }
            last = alone ? KeyMap::Group::Count : row.group;
            if (on) art.box(28, y, kLeft - 28 - 20, h - 2, 10, Color(255, 20, 92, 122));
            art.text(row.label, 44, y + h / 2 - 2, size, kWhite, StringAlignmentNear);
            if (!alone) {
                const bool asks = on && map.choosing;
                const std::wstring text = asks ? L"press it..." : row.bound.empty() ? L"none" : row.bound;
                if (row.bound.empty() && !asks) art.text(text, kLeft - 38, y + h / 2 - 2, size * 0.9f, kSoft, StringAlignmentFar);
                else {
                    const float w = std::max(h * 1.3f, text.size() * size * 0.6f + 20);
                    art.box(kLeft - 34 - w, y + 3, w, h - 8, 7, asks ? Color(255, 255, 190, 90) : on ? tint(row.group) : mix(kIdle, tint(row.group), 0.25f));
                    art.text(text, kLeft - 34 - w / 2, y + h / 2 - 2, size * 0.88f, asks || on ? kDark : kWhite, StringAlignmentCenter, true);
                }
            }
            y += h;
        }
        art.g.ResetClip();
        if (whole > room) { // how much there is, and where this is
            art.box(kLeft - 14, kTop, 4, room, 2, kPlate);
            art.box(kLeft - 14, kTop - shift * room / whole, 4, room * room / whole, 2, kIdle);
        }
    }
    // Where a line of the list is, before it scrolls
    float place(float h, int line) const {
        float y = kTop;
        KeyMap::Group last = KeyMap::Group::Count;
        for (int i = 0; i <= line && i < static_cast<int>(map.rows.size()); ++i) {
            const KeyMap::Row& row = map.rows[i];
            if (row.binding >= 0 && row.group != last) y += h;
            last = row.group;
            if (i < line) y += h;
        }
        return y;
    }

    // Above the picture: the selected line, or what to do now
    void banner() const {
        if (map.rows.empty()) return;
        const KeyMap::Row& row = map.rows[map.selected];
        const Color orange(255, 255, 190, 90);
        if (map.choosing) art.box(kLeft + 14, kTop + 14, kRight - kLeft - 28, 74, 14, fade(orange, 0.2f));
        const wchar_t* const asks[] = { L"Press the new button of the pad", L"Press the new key", L"Flip the switch of the radio, or press its button and let go" };
        art.text(row.label, kLeft + 36, kTop + 38, 28, map.choosing ? orange : kWhite, StringAlignmentNear, true);
        art.text(map.choosing ? std::wstring(asks[static_cast<int>(map.device)]) : row.binding < 0 ? L"" : row.bound.empty() ? L"Nothing does it on this device" : L"Now: " + row.bound,
            kLeft + 36, kTop + 68, 20, map.choosing ? kWhite : kSoft, StringAlignmentNear);
    }

    void foot() const {
        art.paragraph(map.about, 34, kBottom + 14, kWidth - 68, 64, 21, kWhite);
        art.text(map.told, 38, kBottom + 91, 21, Color(255, 255, 208, 110), StringAlignmentNear, true);
        art.line(38, kHeight - 42, kWidth - 38, kHeight - 42, 1, kGroove);
        art.text(map.help, 38, kHeight - 22, 18, kSoft, StringAlignmentNear);
    }

    // A Wii U Pro Controller, what each button does around it
    void pad() const {
        constexpr float cx = kMiddle, dx = cx - 82, ax = cx + 82, y = 530;
        for (const float side : { -1.0f, 1.0f }) art.line(cx + side * 205, 480, cx + side * 262, 650, 104, kBody);
        art.box(cx - 262, 372, 524, 220, 96, kBody);
        struct Spot { uint32_t bit; float x, y, w, h; int side; float label; }; // side: -1 left, 1 right, 0 above
        const Spot spots[] = {
            { 0x80, cx - 236, 304, 112, 34, -1, 0 }, { 0x2000, cx - 236, 344, 128, 28, -1, 1 }, { 0x20000, cx - 150, 432, 0, 0, -1, 2 },
            { 0x1, dx - 13, y - 45, 26, 31, -1, 3 }, { 0x2, dx - 45, y - 13, 31, 26, -1, 4 }, { 0x4000, dx - 13, y + 14, 26, 31, -1, 6 }, { 0x8000, dx + 14, y - 13, 31, 26, -1, 5 },
            { 0x4, cx + 124, 304, 112, 34, 1, 0 }, { 0x200, cx + 108, 344, 128, 28, 1, 1 }, { 0x10000, cx + 150, 432, 0, 0, 1, 2 },
            { 0x8, ax, y - 34, 18, 0, 1, 3 }, { 0x10, ax + 34, y, 18, 0, 1, 4 }, { 0x40, ax, y + 34, 18, 0, 1, 6 }, { 0x20, ax - 34, y, 18, 0, 1, 5 },
            { 0x1000, cx - 34, 440, 12, 0, 0, -1 }, { 0x400, cx + 34, 440, 12, 0, 0, 1 } };
        for (const Spot& s : spots) { // the lines first, under everything
            int action = -1;
            for (int i = 0; i < Controls::kActions; ++i) if (map.controls.pad[i] == s.bit) action = i;
            const bool on = action >= 0 && action == selected();
            const float px = s.h > 0 ? s.x + s.w / 2 : s.x, py = s.h > 0 ? s.y + s.h / 2 : s.y;
            const Color color = on ? tint(KeyMap::groupOf(action)) : Color(90, 206, 216, 223);
            if (s.side == 0) art.line(cx + s.label * 62, 258, px, py, on ? 3.0f : 1.4f, color);
            else {
                const float from = s.side < 0 ? kLeft + 242 : kRight - 242, ly = 236 + s.label * 74;
                art.line(from, ly, from - s.side * 22, ly, on ? 3.0f : 1.4f, color);
                art.line(from - s.side * 22, ly, px, py, on ? 3.0f : 1.4f, color);
            }
        }
        for (const Spot& s : spots) {
            int action = -1;
            for (int i = 0; i < Controls::kActions; ++i) if (map.controls.pad[i] == s.bit) action = i;
            const Look look = lookOf(action, (map.padHeld & s.bit) != 0);
            if (s.h > 0) {
                if (look.halo) art.box(s.x - 6, s.y - 6, s.w + 12, s.h + 12, 14, fade(look.fill, 0.4f));
                art.box(s.x, s.y, s.w, s.h, s.h > 30 && s.w < 60 ? 5.0f : 9.0f, look.fill);
                if (s.w > 60) art.text(padButtonName(s.bit, true), s.x + s.w / 2, s.y + s.h / 2 - 1, 17, look.text, StringAlignmentCenter, true);
            } else if (s.w > 0) {
                if (look.halo) art.disc(s.x, s.y, s.w + 7, fade(look.fill, 0.4f));
                art.disc(s.x, s.y, s.w, look.fill);
                art.text(padButtonName(s.bit, true)[0] ? padButtonName(s.bit, true) : L"+", s.x, s.y - 1, s.w, look.text, StringAlignmentCenter, true);
            } else { // a stick
                const Sticks& now = map.padSticks;
                const float x = s.side < 0 ? now.yaw : now.roll, up = s.side < 0 ? now.throttle : now.pitch;
                art.disc(s.x, s.y, 48, kDark);
                if (look.halo) art.disc(s.x, s.y, 54, fade(look.fill, 0.4f));
                art.arc(s.x, s.y, 46, 0, 360, 3, kGroove);
                art.disc(s.x + std::clamp(x, -1.0f, 1.0f) * 16, s.y - std::clamp(up, -1.0f, 1.0f) * 16, 31, look.fill);
            }
            const std::wstring name = s.bit == 0x400 ? L"+" : padButtonName(s.bit, true), does = s.bit == 0x400 ? L"Options" : action >= 0 ? kShort[action] : L"-";
            const Color text = action >= 0 && action == selected() ? tint(KeyMap::groupOf(action)) : action >= 0 ? kWhite : kSoft;
            if (s.side == 0) {
                chip(cx + s.label * 62 - 22, 228, 44, 30, name, 19, look);
                art.text(does, cx + s.label * 62, 212, 18, text);
            } else {
                const float ly = 236 + s.label * 74;
                chip(s.side < 0 ? kLeft + 172 : kRight - 242, ly - 17, 70, 34, name, 17, look);
                art.text(does, s.side < 0 ? kLeft + 158 : kRight - 158, ly - 1, 20, text, s.side < 0 ? StringAlignmentFar : StringAlignmentNear);
            }
        }
    }

    struct Cap { int vk; float x, y, w, h; };
    static const std::vector<Cap>& caps() { // in keys, as they are on this keyboard: its layout says which letter is where
        static const std::vector<Cap> all = [] {
            std::vector<Cap> out;
            const auto row = [&](float x, float y, std::initializer_list<UINT> codes) {
                for (const UINT code : codes) out.push_back({ static_cast<int>(MapVirtualKeyW(code, MAPVK_VSC_TO_VK)), x++, y, 1, 1 });
            };
            out.push_back({ VK_ESCAPE, 0, 0, 1, 1 });
            row(2, 0, { 0x3B, 0x3C, 0x3D, 0x3E });
            row(6.5f, 0, { 0x3F, 0x40, 0x41, 0x42 });
            row(11, 0, { 0x43, 0x44, 0x57, 0x58 });
            row(0, 1.4f, { 0x29, 2, 3, 4, 5, 6, 7, 8, 9, 0xA, 0xB, 0xC, 0xD });
            out.push_back({ VK_BACK, 13, 1.4f, 2, 1 });
            out.push_back({ VK_TAB, 0, 2.4f, 1.5f, 1 });
            row(1.5f, 2.4f, { 0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18, 0x19, 0x1A, 0x1B });
            out.push_back({ VK_RETURN, 13.75f, 2.4f, 1.25f, 2 });
            out.push_back({ VK_CAPITAL, 0, 3.4f, 1.75f, 1 });
            row(1.75f, 3.4f, { 0x1E, 0x1F, 0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x28, 0x2B });
            out.push_back({ VK_SHIFT, 0, 4.4f, 1.25f, 1 });
            row(1.25f, 4.4f, { 0x56, 0x2C, 0x2D, 0x2E, 0x2F, 0x30, 0x31, 0x32, 0x33, 0x34, 0x35 });
            out.push_back({ VK_SHIFT, 12.25f, 4.4f, 2.75f, 1 });
            out.push_back({ VK_CONTROL, 0, 5.4f, 1.5f, 1 });
            out.push_back({ VK_SPACE, 4, 5.4f, 6, 1 });
            out.push_back({ VK_CONTROL, 13.5f, 5.4f, 1.5f, 1 });
            const int block[2][3] = { { VK_INSERT, VK_HOME, VK_PRIOR }, { VK_DELETE, VK_END, VK_NEXT } };
            for (int i = 0; i < 6; ++i) out.push_back({ block[i / 3][i % 3], 15.4f + i % 3, 1.4f + i / 3, 1, 1 });
            out.push_back({ VK_UP, 16.4f, 4.4f, 1, 1 });
            const int arrows[] = { VK_LEFT, VK_DOWN, VK_RIGHT };
            for (int i = 0; i < 3; ++i) out.push_back({ arrows[i], 15.4f + i, 5.4f, 1, 1 });
            const int pad[] = { VK_DIVIDE, VK_MULTIPLY, VK_SUBTRACT };
            for (int i = 0; i < 3; ++i) out.push_back({ pad[i], 19.8f + i, 1.4f, 1, 1 });
            for (int i = 0; i < 9; ++i) out.push_back({ VK_NUMPAD1 + i, 18.8f + i % 3, 4.4f - i / 3, 1, 1 });
            out.push_back({ VK_ADD, 21.8f, 2.4f, 1, 2 });
            out.push_back({ VK_NUMPAD0, 18.8f, 5.4f, 2, 1 });
            out.push_back({ VK_DECIMAL, 20.8f, 5.4f, 1, 1 });
            return out;
        }();
        return all;
    }

    void keyboard() const {
        constexpr float unit = 43, left = kLeft + (kRight - kLeft - 22.8f * unit) / 2, top = 290;
        for (const Cap& cap : caps()) {
            const bool free = keyAllowed(cap.vk);
            int binding = -1;
            for (int i = 0; free && i < Controls::kKeys; ++i) if (map.controls.key[i] == cap.vk) binding = i;
            const bool down = std::find(map.keysDown.begin(), map.keysDown.end(), cap.vk) != map.keysDown.end();
            Look look = lookOf(binding, down);
            if (!free) look = { Color(255, 34, 41, 50), Color(255, 96, 108, 120), false }; // can't be chosen
            const float x = left + cap.x * unit, y = top + cap.y * unit, w = cap.w * unit - 4, h = cap.h * unit - 4;
            if (look.halo) art.box(x - 5, y - 5, w + 10, h + 10, 11, fade(look.fill, 0.45f));
            art.box(x, y, w, h, 7, look.fill);
            std::wstring name = cap.vk == VK_ESCAPE ? L"ESC" : cap.vk == VK_CAPITAL ? L"" : cap.vk == VK_BACK ? L"BACK" : keyName(cap.vk, true);
            if (name.starts_with(L"N ")) name = name.substr(2);
            art.text(name, x + w / 2, y + h / 2 - 1, name.size() > 4 && w < 50 ? 10.0f : name.size() > 2 ? 12.0f : 18.0f, look.text, StringAlignmentCenter, true);
        }
        const wchar_t* const names[] = { L"Flight", L"Camera", L"Weapons, powers", L"World", L"Flying keys" };
        const float places[] = { 0, 130, 270, 480, 600 };
        for (int i = 0; i < static_cast<int>(KeyMap::Group::Count); ++i) {
            art.box(left + places[i], 628, 20, 20, 5, tint(static_cast<KeyMap::Group>(i)));
            art.text(names[i], left + places[i] + 30, 637, 19, kSoft, StringAlignmentNear);
        }
        art.text(L"The dark keys belong to the menu, to Cemu or to Windows. The mod only listens while Cemu is in front.", left, 684, 18, kSoft, StringAlignmentNear);
    }

    void radio() const {
        if (!map.radio.connected) {
            art.text(L"No radio", kMiddle, 390, 34, kSoft, StringAlignmentCenter, true);
            art.text(L"Plug it in by USB and choose \"joystick\" if it asks.", kMiddle, 440, 22, kSoft);
            return;
        }
        art.text(map.radio.name, kLeft + 36, 216, 22, kAccent, StringAlignmentNear, true);
        const float sticks[2][2] = { { map.radioSticks.yaw, map.radioSticks.throttle }, { map.radioSticks.roll, map.radioSticks.pitch } };
        for (int i = 0; i < 2; ++i) {
            const float x = kLeft + 136 + i * 236.0f, y = 350, reach = 76;
            art.box(x - 100, y - 100, 200, 200, 22, kBody);
            art.line(x - reach, y, x + reach, y, 2, kGroove);
            art.line(x, y - reach, x, y + reach, 2, kGroove);
            if (map.radioReady) {
                art.disc(x + std::clamp(sticks[i][0], -1.0f, 1.0f) * reach, y - std::clamp(sticks[i][1], -1.0f, 1.0f) * reach, 20, fade(kAccent, 0.4f));
                art.disc(x + std::clamp(sticks[i][0], -1.0f, 1.0f) * reach, y - std::clamp(sticks[i][1], -1.0f, 1.0f) * reach, 13, kWhite);
            }
            art.text(i ? L"PITCH / ROLL" : L"THROTTLE / YAW", x, 470, 17, kSoft);
        }
        if (!map.radioReady) art.text(L"Its sticks have to be set up first", kLeft + 36, 520, 22, Color(255, 255, 208, 110), StringAlignmentNear, true);
        const auto bindingOf = [&](int button, int axis, bool above) {
            for (int i = 0; i < Controls::kActions; ++i) {
                const RadioMap::Switch& s = map.radioMap.switches[i];
                if (button >= 0 ? s.button == button : s.button < 0 && s.axis == axis && s.above == above) return i;
            }
            return -1;
        };
        const wchar_t* const names[RadioState::kAxes] = { L"X", L"Y", L"Z", L"RX", L"RY", L"RZ", L"SL", L"DI" };
        for (int i = 0; i < RadioState::kAxes; ++i) { // both ends of a switch may do something
            const float y = 262 + i * 32.0f, x = kRight - 390, w = 300;
            const bool there = map.radio.present >> i & 1;
            art.text(names[i], x - 26, y + 9, 18, there ? kWhite : kIdle);
            art.box(x, y, w, 20, 7, there ? kBody : Color(255, 30, 37, 45));
            if (!there) continue;
            for (const bool above : { false, true }) {
                if (const int action = bindingOf(-1, i, above); action >= 0) art.box(above ? x + w * 0.75f : x, y, w * 0.25f, 20, 7, lookOf(action, false).fill);
            }
            art.disc(x + 10 + (w - 20) * (std::clamp(map.radio.axes[i], -1.0f, 1.0f) + 1) / 2, y + 10, 8, kWhite);
        }
        for (int i = 0; i < 32; ++i) {
            const float x = kLeft + 58 + i % 16 * 59.6f, y = 590 + i / 16 * 62.0f;
            const Look look = lookOf(bindingOf(i, -1, false), map.radio.buttons >> i & 1);
            if (look.halo) art.disc(x, y, 30, fade(look.fill, 0.4f));
            art.disc(x, y, 23, look.fill);
            art.text(std::to_wstring(i + 1), x, y - 1, 18, look.text, StringAlignmentCenter, true);
        }
        art.text(L"Its buttons light up when they are pressed: this is how to find which one is which.", kLeft + 36, 724, 18, kSoft, StringAlignmentNear);
    }
};
}

KeyMap::Group KeyMap::groupOf(int binding) {
    switch (binding) {
        case RadioMap::Launch: case RadioMap::Mode: case RadioMap::Recover: return Group::Flight;
        case RadioMap::View: case RadioMap::TiltUp: case RadioMap::TiltDown: case RadioMap::Record: return Group::Camera;
        case RadioMap::Laser: case RadioMap::NextShot: case RadioMap::Lock: case RadioMap::UseRune: case RadioMap::NextRune: return Group::Weapons;
        case RadioMap::Magnet: case RadioMap::Interact: case RadioMap::Map: return Group::World;
        default: return Group::Sticks;
    }
}

uint64_t KeyMap::look() const {
    Key key;
    key.add(device).add(selected).add(choosing).add(about).add(told).add(help).add(controls).add(rows.size());
    for (const Row& row : rows) key.add(row.binding).add(row.label).add(row.bound);
    if (device == Device::Pad) {
        key.add(padHeld & 0x3FFFF);
        for (const float stick : { padSticks.throttle, padSticks.yaw, padSticks.pitch, padSticks.roll }) key.steps(stick, 15);
    } else if (device == Device::Keyboard) {
        for (const int vk : keysDown) key.add(vk);
    }
    key.add(radio.connected);
    if (device == Device::Radio) {
        key.add(radioReady).add(radio.name).add(radio.present).add(radio.buttons);
        for (const float axis : radio.axes) key.steps(axis, 30);
        for (const RadioMap::Switch& s : radioMap.switches) key.add(s.button).add(s.axis).add(s.above);
    }
    return key.value;
}

Placed paintKeyMap(const KeyMap& map, int screenWidth, int screenHeight) {
    if (!startGdiplus()) return {};
    const float scale = std::min(screenWidth / 1920.0f, screenHeight / 1080.0f);
    return canvas(kWidth, kHeight, scale, (screenWidth - kWidth * scale) / 2, (screenHeight - kHeight * scale) / 2, [&](Graphics&, const Artist& art) {
        const Painter paint{ map, art };
        paint.frame();
        paint.list();
        paint.banner();
        if (map.device == KeyMap::Device::Pad) paint.pad();
        else if (map.device == KeyMap::Device::Keyboard) paint.keyboard();
        else paint.radio();
        paint.foot();
    });
}
