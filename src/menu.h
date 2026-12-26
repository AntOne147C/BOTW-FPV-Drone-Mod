#pragma once
#include <string>
#include <vector>

#include "radio.h"
#include "settings.h"

// The options menu, without anything about input devices or drawing.
struct KeyMap;

class Menu {
public:
    enum class Key { Up, Down, Left, Right, Accept, Back, Toggle, Clear };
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
    // The page of the buttons and keys is shown: it has its own picture, and no lines.
    bool mapping() const { return m_open && m_page == Page::Controls && !m_learning && !m_calibrating; }
    KeyMap keyMap() const; // without what is pressed now
    // A button or a key is being chosen: everything pressed goes to the two functions below.
    bool choosing() const { return m_open && m_binding >= 0; }
    bool learning() const { return m_open && m_learning; }
    void padButton(uint32_t button);
    void keyboardKey(int vk);
    // The FPV radio, on every picture. `ready` = its sticks are known.
    void radio(const RadioState& state, bool ready, float dt);
    // True once after its setup was completed
    bool takeRadio(RadioMap& out);
    // True once after something changed that is worth saving
    bool takeChanged();

    std::wstring status; // e.g. the current wind
    int timeNow = -1, weatherNow = -1; // in the game, see Settings. -1 = not known
    bool noBetaflight = false; // it can't start
    RadioMap radioMap;         // what the radio does now
    std::vector<Line> lines() const;

private:
    enum class Item {
        // first page: what changes from one flight to the next
        Drone, View, Mode, Collisions, Weather, Time, Enemies, Interactions, Controls, More,
        // second page: set once
        Flight, Speed, Camera, FieldOfView, Tilt, Rate, Ramming, Magnet, OnFoot, Powers, Weapons, BombPower, LaserPower, LaserShot, Volley, LightningPower, Effect, Display, StickView, FilmDisplay, Sounds, Link, Throttle, Radio, Calibrate, Reset
    };
    enum class Page { First, More, Controls, Count };
    int& selected() { return m_rows[static_cast<int>(m_page)]; }
    void show(Page page) { m_page = page; selected() = 0; }
    std::wstring press(RadioMap::Action action) const; // what to press for it
    std::vector<Item> items() const; // of the page being shown
    void change(Item item, int step);
    void accept(Item item);
    std::wstring value(Item item) const;
    std::wstring describe(Item item) const;
    // The page of the buttons and keys. A binding is an action, or kActions + a key that flies.
    std::vector<int> bindings() const; // its lines
    void mapKey(Key key);
    void choose(int binding);
    void clear(int binding);
    void chosen(const std::wstring& was, const std::wstring& now, int other);
    std::wstring bound(int binding) const;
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
    Page m_page = Page::First;
    int m_rows[static_cast<int>(Page::Count)] = {}; // the selected line of each
    bool m_weatherHeld = false; // the weather was locked as it was
    int m_device = 0;    // of the page of the buttons and keys, a KeyMap::Device
    int m_binding = -1;  // being chosen
    std::wstring m_told; // what the last change did
};
