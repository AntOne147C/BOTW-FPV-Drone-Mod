#pragma once
#include <cstdint>
#include <string>

#include "drone.h"

// FPV radios plugged in by USB, seen as a joystick. Nothing here talks to Windows, see radio_device.h.

struct RadioState {
    static constexpr int kAxes = 8; // X Y Z Rx Ry Rz slider dial
    bool connected = false;
    uint16_t vendor = 0, product = 0;
    std::wstring name;
    uint32_t present = 0;  // one bit per axis it has
    float axes[kAxes] = {}; // -1..1
    uint32_t buttons = 0;
};

// A raw value of the USB report brought to -1..1. `low` and `high` are what the device says it can send.
float radioAxis(uint16_t vendor, uint32_t raw, int bits, long low, long high);

// Radios whose first four axes are known: roll, pitch, throttle, yaw.
bool knownRadio(uint16_t vendor, uint16_t product, const std::wstring& name);
// Game pads: Cemu takes care of those.
bool gamePad(uint16_t vendor);

struct RadioMap {
    enum Stick { Throttle, Yaw, Pitch, Roll, kSticks };
    enum Action { Launch, Mode, Recover, View, UseRune, NextRune, TiltUp, TiltDown, Record, Laser, NextShot, Lock, Magnet, Interact, Map, kActions }; // saved in this order
    struct Axis {
        int index = -1;
        float low = -1, centre = 0, high = 1;
        bool inverted = false;
    };
    struct Switch {
        int button = -1, axis = -1; // one of them at most
        float threshold = 0;        // of the axis
        bool above = true;          // on when above the threshold
        bool stays = false;         // a switch, not a button that comes back by itself
        bool used() const { return button >= 0 || axis >= 0; }
        bool on(const RadioState& s) const;
    };
    Axis sticks[kSticks];
    Switch switches[kActions];

    static RadioMap usual();
    // What the buttons of the DJI RC 3 do when nothing else was chosen: ARM (start/stop) launches and lands, the left
    // switch tilts the camera...
    void useDjiButtons(uint16_t vendor, uint16_t product);
    bool complete() const;
    Sticks read(const RadioState& s) const;
    // Unknown or damaged lines are ignored. False when a stick is missing.
    bool load(const wchar_t* path);
    bool save(const wchar_t* path) const;
};

// Actions are saved by number. v0.3.0 had 13 of them, with the lightning between the ammunition and the lock.
// `saved`: how many the file has. -1 when it isn't an action any more.
inline int savedAction(int saved, int i) {
    if (saved == 13 && i >= 11) return i == 12 ? RadioMap::Lock : -1;
    return i >= 0 && i < RadioMap::kActions ? i : -1;
}

// Learns which axis is which by asking to move them one by one.
class RadioSetup {
public:
    enum class Step { Range, Throttle, Yaw, Pitch, Roll, Launch, Mode, Recover, View, UseRune, NextRune, TiltUp, TiltDown, Record, Laser, NextShot, Lock, Magnet, Interact, Map, Done };

    void begin();
    void beginOne(const RadioMap& map, RadioMap::Action action); // only this switch, the rest stays
    void update(const RadioState& s, float dt);
    void skip(); // a switch that isn't wanted
    Step step() const { return m_step; }
    bool canSkip() const { return m_step >= Step::Launch && m_step < Step::Done; }
    float travel(int axis) const; // 0..1, how much of it was seen in the first step
    const RadioMap& map() const { return m_map; }

private:
    void next();
    bool taken(int axis) const;
    bool otherEnd(int axis, float value) const;

    Step m_step = Step::Range;
    RadioMap m_map;
    float m_low[RadioState::kAxes], m_high[RadioState::kAxes], m_rest[RadioState::kAxes];
    RadioState m_start; // when the step began
    bool m_started = false;
    float m_still = 0;  // seconds without movement
    int m_found = -1;   // axis or 100 + button being watched
    float m_peak = 0, m_time = 0;
    int m_only = -1;    // the only switch being chosen
    float m_middle = 0; // where the switch for the tilt was before going up
};

// Turns switches into what the pilot wants. A switch gives a state, a button swaps it.
class RadioActions {
public:
    enum class Wish { None, On, Off, Swap };
    void update(const RadioMap& map, const RadioState& s);
    // The next update only looks where the switches are.
    void forget() { m_known = false; }
    Wish wish(RadioMap::Action a) const { return m_wish[a]; }
    bool on(RadioMap::Action a) const { return m_on[a]; }
    // Still on, since it was seen being pressed or flipped
    bool held(RadioMap::Action a) const { return m_held[a]; }

private:
    bool m_known = false;
    bool m_on[RadioMap::kActions] = {}, m_held[RadioMap::kActions] = {};
    Wish m_wish[RadioMap::kActions] = {};
};

// Radio or pad: the last one whose sticks moved flies.
class StickSource {
public:
    void update(const Sticks& pad, const Sticks& radio, bool radioReady);
    void useRadio() { m_radio = true; }
    bool radio() const { return m_radio; }

private:
    bool m_radio = false, m_ready = false;
    Sticks m_pad, m_stick;
};
