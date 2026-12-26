#pragma once
#include <cstdint>
#include <string>

#include "radio.h"

// Which button of the pad and which key does what. The buttons of an FPV radio are in its RadioMap.
struct Controls {
    static constexpr int kActions = RadioMap::kActions; // same order
    enum Fly { ThrottleUp, ThrottleDown, YawLeft, YawRight, PitchForward, PitchBack, RollLeft, RollRight, kFly };
    static constexpr int kKeys = kActions + kFly; // the keys of the actions, then those that fly

    uint32_t pad[kActions]; // one bit of the pad each
    int key[kKeys];         // virtual key codes

    Controls(); // what the mod always used, by position on the keyboard for WASD and the digits

    // Whatever used it before gets the old one in exchange. False when it can't be chosen.
    bool setPad(int action, uint32_t button);
    bool setKey(int index, int vk);
    // Nothing does it any more. Refused for the launch: there must be a way to stop.
    bool clearPad(int action);
    bool clearKey(int index);
    bool operator==(const Controls&) const = default;
};

bool padButtonAllowed(uint32_t button);
bool keyAllowed(int vk);
// The short names are for the flight display.
const wchar_t* padButtonName(uint32_t button, bool small = false);
std::wstring keyName(int vk, bool small = false);
std::wstring switchName(const RadioMap::Switch& s, bool small = false);
