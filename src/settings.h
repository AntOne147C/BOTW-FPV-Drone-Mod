#pragma once
#include "airframe.h"
#include "stick_calibration.h"

// Everything the options menu changes. Kept in BotwFpv.ini, next to the DLL.
enum class Enemies { // and animals
    Ignore,  // nobody notices Link or the drone
    Curious, // they hear the drone and come to look
    Attack,  // they see the drone and go after it
    Count
};

struct Settings {
    bool display = true;       // the flight display
    Model model = Model::Freestyle;
    bool chase = false;        // seen from behind instead of from its camera
    bool betaflight = true;    // real flight controller, else the simple model
    int flightSpeed = 100;     // %, of the real drone, simple model only
    Enemies enemies = Enemies::Ignore;
    bool ramming = true;       // enemies hit by the drone are hurt
    bool realistic = false;    // crashes and blows make the drone tumble
    int weather = -1;          // -1 = as the game decides, else a Weather
    int weatherEffect = 100;   // %, on the drone
    bool acro = false;
    int cameraTilt = 20;       // degrees, negative = looks down
    int maxTilt = 55;          // degrees, angle mode
    int maxRate = 550;         // degrees/s, acro
    int sounds = 70;           // %, volume of the drone
    bool linkFollows = true;
    bool realThrottle = false; // see Drone
    StickCalibration sticks;

    // Unknown or damaged lines are ignored, values are brought back in range.
    bool load(const wchar_t* path);
    bool save(const wchar_t* path) const;
    void clamp();
};
