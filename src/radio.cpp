#include "radio.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <cwctype>
#include <utility>

namespace {
constexpr uint16_t kDji = 0x2CA3;
constexpr float kDeadband = 0.015f;

float largestMove(const Sticks& a, const Sticks& b) {
    return std::max({ std::fabs(a.throttle - b.throttle), std::fabs(a.yaw - b.yaw), std::fabs(a.pitch - b.pitch), std::fabs(a.roll - b.roll) });
}
}

float radioAxis(uint16_t vendor, uint32_t raw, int bits, long low, long high) {
    if (bits < 1 || bits > 32) {
        return 0;
    }
    const uint32_t mask = bits == 32 ? ~0u : (1u << bits) - 1;
    const auto asSigned = [&](uint32_t v) {
        v &= mask;
        return static_cast<double>(static_cast<int32_t>(bits < 32 && (v >> (bits - 1)) ? v | ~mask : v));
    };
    double value, from, to;
    if (vendor == kDji && bits == 16) { // sticks go from -660 to 660, whatever it says
        value = asSigned(raw);
        from = -660;
        to = 660;
    } else if (low < 0 && high > low) {
        value = asSigned(raw);
        from = low;
        to = high;
    } else { // a maximum of 65535 is often written as -1
        value = raw & mask;
        from = static_cast<uint32_t>(low) & mask;
        to = static_cast<uint32_t>(high) & mask;
    }
    return to > from ? std::clamp(static_cast<float>((value - from) / (to - from) * 2 - 1), -1.0f, 1.0f) : 0.0f;
}

bool knownRadio(uint16_t vendor, uint16_t product, const std::wstring& name) {
    if (vendor == kDji || (vendor == 0x1209 && product == 0x4F54) || (vendor == 0x0483 && product == 0x5710)) {
        return true;
    }
    std::wstring small = name;
    std::transform(small.begin(), small.end(), small.begin(), [](wchar_t c) { return static_cast<wchar_t>(std::towlower(c)); });
    for (const wchar_t* part : { L"edgetx", L"opentx", L"radiomaster", L"taranis", L"frsky", L"jumper", L"tx16s" }) {
        if (small.find(part) != std::wstring::npos) return true;
    }
    return false;
}

bool gamePad(uint16_t vendor) {
    for (int maker : { 0x057E, 0x045E, 0x054C, 0x28DE, 0x0F0D, 0x20D6, 0x0E6F, 0x2DC8 }) { // Nintendo, Microsoft, Sony, Valve, HORI, PowerA, PDP, 8BitDo
        if (vendor == maker) return true;
    }
    return false;
}

bool RadioMap::Switch::on(const RadioState& s) const {
    if (button >= 0 && button < 32) {
        return (s.buttons >> button & 1) != 0;
    }
    return axis >= 0 && axis < RadioState::kAxes && (s.axes[axis] > threshold) == above;
}

RadioMap RadioMap::usual() {
    RadioMap map;
    map.sticks[Roll].index = 0;
    map.sticks[Pitch].index = 1;
    map.sticks[Throttle].index = 2;
    map.sticks[Yaw].index = 3;
    return map;
}

void RadioMap::useDjiButtons(uint16_t vendor, uint16_t product) {
    if (vendor != kDji || product != 0x1021) {
        return;
    }
    // Counted from 0. The left switch has three positions: up, middle (no button) and down.
    constexpr struct { Action action; int button; } kButtons[] = {
        { Launch, 3 },                   // ARM, top right
        { TiltUp, 7 }, { TiltDown, 6 },  // left switch
        { UseRune, 0 },                  // C1
        { NextRune, 1 },                 // at the back, bottom right
        { Recover, 2 } };                // top left
    for (const auto& usual : kButtons) {
        if (!switches[usual.action].used() && std::none_of(switches, switches + kActions, [&](const Switch& s) { return s.button == usual.button; })) {
            switches[usual.action].button = usual.button;
        }
    }
}

bool RadioMap::complete() const {
    return std::all_of(sticks, sticks + kSticks, [](const Axis& a) {
        return a.index >= 0 && a.index < RadioState::kAxes && a.low < a.centre - 0.1f && a.high > a.centre + 0.1f;
    });
}

Sticks RadioMap::read(const RadioState& s) const {
    float out[kSticks] = {};
    for (int i = 0; i < kSticks && complete(); ++i) {
        const Axis& a = sticks[i];
        const float away = s.axes[a.index] - a.centre;
        float v = std::clamp(away / (away < 0 ? a.centre - a.low : a.high - a.centre), -1.0f, 1.0f);
        if (i != Throttle) {
            v = std::fabs(v) < kDeadband ? 0 : (v - std::copysign(kDeadband, v)) / (1 - kDeadband);
        }
        out[i] = a.inverted ? -v : v;
    }
    return { out[Throttle], out[Yaw], out[Pitch], out[Roll] };
}

bool RadioMap::load(const wchar_t* path) {
    std::FILE* file = nullptr;
    if (_wfopen_s(&file, path, L"r") != 0) {
        return false;
    }
    Switch found[32];
    int saved = 0;
    char line[128];
    while (std::fgets(line, sizeof line, file)) {
        int i, index, inverted, button, axis, above, stays;
        float low, centre, high, threshold;
        if (sscanf_s(line, "stick%d=%d %f %f %f %d", &i, &index, &low, &centre, &high, &inverted) == 6 && i >= 0 && i < kSticks
            && std::isfinite(low) && std::isfinite(centre) && std::isfinite(high)) {
            sticks[i] = { index, low, centre, high, inverted != 0 };
        } else if (sscanf_s(line, "switch%d=%d %d %f %d %d", &i, &button, &axis, &threshold, &above, &stays) == 6 && i >= 0 && i < static_cast<int>(std::size(found))
            && button < 32 && axis < RadioState::kAxes && std::isfinite(threshold)) {
            found[i] = { button, axis, threshold, above != 0, stays != 0 };
            saved = std::max(saved, i + 1);
        }
    }
    std::fclose(file);
    for (int i = 0; i < saved; ++i) if (const int action = savedAction(saved, i); action >= 0) switches[action] = found[i];
    return complete();
}

bool RadioMap::save(const wchar_t* path) const {
    std::FILE* file = nullptr;
    if (_wfopen_s(&file, path, L"w") != 0) {
        return false;
    }
    for (int i = 0; i < kSticks; ++i) {
        const Axis& a = sticks[i];
        std::fprintf(file, "stick%d=%d %.3f %.3f %.3f %d\n", i, a.index, a.low, a.centre, a.high, a.inverted);
    }
    for (int i = 0; i < kActions; ++i) {
        const Switch& s = switches[i];
        std::fprintf(file, "switch%d=%d %d %.3f %d %d\n", i, s.button, s.axis, s.threshold, s.above, s.stays);
    }
    return std::fclose(file) == 0;
}

void RadioSetup::begin() {
    *this = {};
    std::fill(m_low, m_low + RadioState::kAxes, 1.0f);
    std::fill(m_high, m_high + RadioState::kAxes, -1.0f);
}

void RadioSetup::beginOne(const RadioMap& map, RadioMap::Action action) {
    begin();
    m_map = map;
    m_only = action;
    m_step = static_cast<Step>(static_cast<int>(Step::Launch) + action);
}

float RadioSetup::travel(int axis) const {
    // Switches jump from one end to the other: both ends are needed, that's enough for sticks too.
    return std::clamp(std::min(m_high[axis], -m_low[axis]) / 0.45f, 0.0f, 1.0f);
}

bool RadioSetup::taken(int axis) const {
    return std::any_of(m_map.sticks, m_map.sticks + RadioMap::kSticks, [&](const auto& a) { return a.index == axis; })
        || (m_only < 0 && std::any_of(m_map.switches, m_map.switches + RadioMap::kActions, [&](const auto& s) { return s.axis == axis; }));
}

// Both ends of one switch may tilt the camera, one way each.
bool RadioSetup::otherEnd(int axis, float value) const {
    const RadioMap::Switch& up = m_map.switches[RadioMap::TiltUp];
    return m_step == Step::TiltDown && up.axis == axis && (up.above ? m_middle - value : value - m_middle) > 0.4f;
}

void RadioSetup::next() {
    m_step = m_only >= 0 ? Step::Done : static_cast<Step>(static_cast<int>(m_step) + 1);
    m_started = false;
    m_found = -1;
    m_still = m_time = 0;
}

void RadioSetup::skip() {
    if (!canSkip()) return;
    if (m_only >= 0) m_map.switches[m_only] = {};
    next();
}

void RadioSetup::update(const RadioState& s, float dt) {
    if (!s.connected || m_step == Step::Done) {
        return;
    }
    if (!m_started) {
        m_started = true;
        m_start = s;
    }
    if (m_step == Step::Range) {
        int ready = 0;
        bool moved = false;
        for (int i = 0; i < RadioState::kAxes; ++i) {
            if (!(s.present >> i & 1)) continue;
            m_low[i] = std::min(m_low[i], s.axes[i]);
            m_high[i] = std::max(m_high[i], s.axes[i]);
            ready += travel(i) >= 1;
            moved = moved || std::fabs(s.axes[i] - m_start.axes[i]) > 0.02f;
        }
        if (moved) m_start = s;
        m_still = moved || ready < 4 ? 0 : m_still + dt;
        if (m_still > 1.5f) {
            for (int i = 0; i < RadioState::kAxes; ++i) {
                const float middle = (m_low[i] + m_high[i]) / 2;
                m_rest[i] = std::fabs(s.axes[i] - middle) < 0.15f ? s.axes[i] : middle;
            }
            next();
        }
        return;
    }
    if (m_step < Step::Launch) {
        int moving = -1;
        for (int i = 0; i < RadioState::kAxes; ++i) {
            if (!(s.present >> i & 1) || travel(i) < 1 || taken(i) || std::fabs(s.axes[i] - m_start.axes[i]) < 0.5f) continue;
            const float end = s.axes[i] > m_rest[i] ? m_high[i] : m_low[i];
            if ((s.axes[i] - m_rest[i]) / (end - m_rest[i]) > 0.7f) moving = i;
        }
        m_time = moving >= 0 && moving == m_found ? m_time + dt : 0;
        m_found = moving;
        if (m_time > 0.2f) {
            const int stick = static_cast<int>(m_step) - static_cast<int>(Step::Throttle);
            // A little less than the ends, so full deflection is easy to hold.
            const float rest = m_rest[moving];
            m_map.sticks[stick] = { moving, rest + (m_low[moving] - rest) * 0.98f, rest, rest + (m_high[moving] - rest) * 0.98f, s.axes[moving] < rest };
            next();
        }
        return;
    }
    // A switch or a button: see what changes, then whether it comes back by itself.
    if (m_found < 0) {
        const uint32_t fresh = s.buttons & ~m_start.buttons, gone = m_start.buttons & ~s.buttons;
        for (int i = 0; i < 32 && m_found < 0; ++i) {
            const bool used = m_only < 0 && std::any_of(m_map.switches, m_map.switches + RadioMap::kActions, [&](const auto& w) { return w.button == i; });
            if (fresh >> i & 1 && !used) m_found = 100 + i;
        }
        for (int i = 0; i < RadioState::kAxes && m_found < 0; ++i) {
            if ((s.present >> i & 1) && ((!taken(i) && std::fabs(s.axes[i] - m_start.axes[i]) > 0.5f) || otherEnd(i, s.axes[i]))) m_found = i;
        }
        m_start.buttons &= ~gone; // released since: may be pressed again
        m_time = 0;
        m_peak = m_found >= 0 && m_found < 100 ? s.axes[m_found] : 0;
        return;
    }
    m_time += dt;
    if (m_found < 100 && std::fabs(s.axes[m_found] - m_start.axes[m_found]) > std::fabs(m_peak - m_start.axes[m_found])) {
        m_peak = s.axes[m_found];
    }
    if (m_time > 1.2f) {
        RadioMap::Switch& w = m_map.switches[static_cast<int>(m_step) - static_cast<int>(Step::Launch)];
        const RadioMap::Switch old = std::exchange(w, {});
        if (m_found >= 100) {
            w.button = m_found - 100;
        } else {
            const float from = taken(m_found) ? m_middle : m_start.axes[m_found];
            if (m_step == Step::TiltUp) m_middle = from;
            w.axis = m_found;
            w.threshold = (from + m_peak) / 2;
            w.above = m_peak > from;
        }
        w.stays = w.on(s);
        if (m_only >= 0) { // whatever used it before gets the old one in exchange
            for (int i = 0; i < RadioMap::kActions; ++i) {
                RadioMap::Switch& other = m_map.switches[i];
                if (i != m_only && other.used() && other.button == w.button && other.axis == w.axis && (w.axis < 0 || other.above == w.above)) other = old;
            }
        }
        next();
    }
}

void RadioActions::update(const RadioMap& map, const RadioState& s) {
    for (int i = 0; i < RadioMap::kActions; ++i) {
        const RadioMap::Switch& w = map.switches[i];
        const bool on = s.connected && w.on(s);
        m_wish[i] = !m_known || !s.connected || on == m_on[i] ? Wish::None : w.stays ? (on ? Wish::On : Wish::Off) : on ? Wish::Swap : Wish::None;
        m_held[i] = on && (m_held[i] || (m_known && !m_on[i]));
        m_on[i] = on;
    }
    m_known = s.connected;
}

void StickSource::update(const Sticks& pad, const Sticks& radio, bool radioReady) {
    constexpr float kMoved = 0.15f;
    if (!radioReady) {
        m_radio = m_ready = false;
        return;
    }
    if (!m_ready) {
        m_ready = true;
        m_pad = pad;
        m_stick = radio;
    }
    if (largestMove(radio, m_stick) > kMoved) {
        m_radio = true;
        m_stick = radio;
        m_pad = pad;
    } else if (largestMove(pad, m_pad) > kMoved) {
        // Coming back to the centre isn't using it.
        if (largestMove(pad, {}) > kMoved) m_radio = false;
        m_pad = pad;
        m_stick = radio;
    }
}
