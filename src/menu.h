#pragma once
#include <string>
#include <vector>

#include "radio.h"
#include "settings.h"

// The options menu, without anything about input devices or drawing.
class Menu {
public:
    enum class Key { Up, Down, Left, Right, Accept, Back, Toggle };
    enum class Style { Title, Status, Row, Selected, Text, Describe, Help };
    struct Line {
        Style style;
        std::wstring label, value;
        float bar = -1; // 0..1, drawn as a gauge when not negative
        bool choice = false; // left and right change the value
        bool operator==(const Line&) const = default;
    };

    explicit Menu(Settings& settings) : m_settings(settings) {}

    bool open() const { return m_open; }
    bool calibrating() const { return m_open && m_calibrating; }
    void key(Key key);
    // Raw sticks, on every read of the pad
    void sample(const Sticks& sticks);
    // The FPV radio, on every picture. `ready` = its sticks are known.
    void radio(const RadioState& state, bool ready, float dt);
    // True once after its setup was completed
    bool takeRadio(RadioMap& out);
    // True once after something changed that is worth saving
    bool takeChanged();

    std::wstring status; // e.g. the current wind
    bool noBetaflight = false; // it can't start
    std::vector<Line> lines() const;

private:
    enum class Item {
        // first page: what changes from one flight to the next
        Drone, View, Mode, Collisions, Weather, Enemies, More,
        // second page: set once
        Flight, Speed, Camera, Tilt, Rate, Ramming, Effect, Display, Sounds, Link, Throttle, Radio, Calibrate, Reset
    };
    std::vector<Item> items() const; // of the page being shown
    void change(Item item, int step);
    void accept(Item item);
    std::wstring value(Item item) const;
    std::wstring describe(Item item) const;
    void addRadioSetup(std::vector<Line>& out) const;

    Settings& m_settings;
    bool m_open = false;
    bool m_calibrating = false;
    bool m_changed = false;
    bool m_learning = false; // the radio
    bool m_learnt = false;
    RadioSetup m_setup;
    RadioState m_radio;
    bool m_radioReady = false;
    bool m_done = false; // the calibration that just ended worked
    bool m_more = false; // second page
    int m_first = 0;     // selected line of the first page
    int m_second = 0;
};
