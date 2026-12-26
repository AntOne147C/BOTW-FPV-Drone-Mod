#pragma once
#include "airframe.h"
#include "controls.h"
#include "stick_calibration.h"

// Everything the options menu changes. Kept in BotwFpv.ini, next to the DLL.
enum class Enemies { // and animals
    Ignore,  // nobody notices Link or the drone
    Curious, // they hear the drone and come to look
    Attack,  // they see the drone and go after it
    Count
};

enum class StickView { Off, Sticks, Buttons, Count }; // Buttons = the sticks too
// What the videos show over the world and the drone. The first two have the numbers of an older on / off setting.
enum class FilmView { Nothing, Everything, Sticks, Buttons, Count };

struct Settings {
    bool display = true;       // the flight display
    Model model = Model::Freestyle;
    bool chase = false;        // seen from behind instead of from its camera
    bool betaflight = true;    // real flight controller, else the simple model
    int flightSpeed = 100;     // %, of the real drone, simple model only
    Enemies enemies = Enemies::Ignore;
    bool ramming = true;       // enemies hit by the drone are hurt
    bool magnet = true;        // the beam that carries Link and enemies
    bool interactions = false; // the drone does what Link would: talks, opens, takes...
    bool linkOnFoot = false;   // with that, Link is seen between two flights instead of the drone
    bool allPowers = false;    // every Sheikah power at once, else those Link received from the shrines
    bool armAll = false;       // every drone has the bombs, the laser and the lightning, else only the Sheikah one
    int bombPower = 100, laserPower = 100, lightningPower = 100; // %, of the damage they do in the game
    int laserShot = 0;         // see laserShotOf()
    int volley = 1;            // how many it shoots at once: 1, 2, 3 or 5
    bool realistic = false;    // crashes and blows make the drone tumble
    bool onlyGround = false;   // it goes through everything else. Never with the one above
    int weather = -1;          // -1 = as the game decides, else a Weather
    int time = -1;             // minutes since midnight, always the same. -1 = as in the game
    int weatherEffect = 100;   // %, on the drone
    bool acro = false;
    static constexpr int kLowestTilt = -90, kHighestTilt = 50;
    int cameraTilt = 20;       // degrees, negative = looks down
    int fieldOfView = 50;      // degrees, from top to bottom. 50 is the game's own
    int maxTilt = 55;          // degrees, angle mode
    int maxRate = 550;         // degrees/s, acro
    int sounds = 70;           // %, volume of the drone
    bool linkFollows = true;
    bool realThrottle = false; // see Drone
    StickView stickView = StickView::Off; // on the screen
    FilmView filmView = FilmView::Everything; // in the videos
    StickCalibration sticks;
    Controls controls;

    bool armed() const { return armAll || airframeOf(model).armed; }

    // Unknown or damaged lines are ignored, values are brought back in range.
    bool load(const wchar_t* path);
    bool save(const wchar_t* path) const;
    void clamp();
};
