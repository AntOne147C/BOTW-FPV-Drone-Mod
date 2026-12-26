#pragma once
#include <cstdint>

#include "drone.h"

// Same numbers as in the game
enum class Weather { BlueSky, Cloudy, Rain, HeavyRain, Snow, HeavySnow, Storm, StormRain, SunnyRain, Count };
const wchar_t* weatherName(Weather weather);

// What the game says about the place the player is in
struct Conditions {
    Weather weather = Weather::BlueSky;
    Vec3 windDirection{ 1, 0, 0 };
    float windSpeed = 0;   // m/s
    bool outdoors = true;  // false in shrines
    float strength = 1;    // player's choice, 0 = weather has no effect
    Vec3 updraft;          // m/s, the rising air it is in, whatever the weather
};

// Turns the game's weather into the air around the drone: wind that grows with height, shelter behind
// walls and hills, none in a house or a cave, gusts, rain and snow. Asks for one ray per step to learn about the surroundings.
class Airflow {
public:
    void reset();
    void beginStep(Vec3 drone, const Conditions& conditions, float dt);
    bool nextRay(Ray& out) const;
    void rayResult(bool hit, Vec3 hitPos);

    const Air& air() const { return m_air; }
    // Metres to the ground or the water, negative when there is nothing below
    float ground() const { return m_ground; }
    float open() const { return m_open; } // 0 = in a house, 1 = outside

private:
    float gaussian();

    enum Probe { Below, Upwind, Above, Around, ProbeCount };
    static constexpr int kSides = 8;
    Vec3 m_pos;
    Vec3 m_direction{ 1, 0, 0 };
    int m_probe = 0;
    bool m_pending = false;
    float m_free[ProbeCount];      // free distance found by each probe
    float m_ground = -1;
    float m_height, m_shelter, m_roof; // smoothed: metres, 0..1, 0..1
    bool m_walls[kSides];          // is there one on that side?
    int m_side = 0;                // the one looked at
    float m_open;                  // smoothed: 0 = in a house, 1 = outside

    float m_speed = 0, m_gusts = 0, m_rain = 0; // smoothed, so that weather changes are gradual
    Vec3 m_updraft;
    Vec3 m_slow, m_fast;           // turbulence, unit strength
    Vec3 m_twist;
    uint32_t m_random = 0x2F6E2B1;
    Air m_air;

public:
    Airflow() { reset(); }
};
