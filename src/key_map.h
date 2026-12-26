#pragma once
#include <string>
#include <vector>

#include "controls.h"
#include "panel.h"

// The page where buttons and keys are chosen: a list of what the drone can do, and a picture of the device that lights up
// with what is pressed.
struct KeyMap {
    enum class Device { Pad, Keyboard, Radio, Count };
    enum class Group { Flight, Camera, Weapons, World, Sticks, Count };
    static constexpr int kReset = -1, kSetup = -2; // lines that aren't about one thing
    struct Row {
        int binding = 0; // an action, kActions + a key that flies, or one of the above
        std::wstring label, bound;
        Group group = Group::Flight;
    };
    Device device = Device::Pad;
    std::vector<Row> rows;
    int selected = 0;
    bool choosing = false;
    std::wstring about, told, help;

    // Now, on the devices
    Controls controls;
    uint32_t padHeld = 0;
    Sticks padSticks, radioSticks;
    std::vector<int> keysDown;
    RadioState radio;
    bool radioReady = false;
    RadioMap radioMap;

    static Group groupOf(int binding);
    uint64_t look() const; // the same number, the same picture
};
// In the middle of the screen
Placed paintKeyMap(const KeyMap& map, int screenWidth, int screenHeight);
