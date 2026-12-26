#pragma once
#include <algorithm>
#include <cmath>
#include <iterator>

#include "vec.h"

// What the laser shoots, one of the game's own actors. The player chooses, or its power does: the stronger, the
// more impressive.
struct LaserShot {
    int from;           // %, of the power of a Guardian. Negative = only when it is chosen
    const char* actor;
    bool arrow;         // needs to be told how to fly
    bool light;         // sounds like a bow, not like a Guardian
    float speed;        // m/s it is thrown at, 0 = it knows by itself
    const wchar_t* name;
    const wchar_t* what;
    bool object = false; // an object of the world, not one of the game's projectiles
    float drag = 0;      // part of its speed the air takes away, per second
    bool orbit = false;  // doesn't leave: it circles the drone, see Orbit
};

// Their order is saved in the settings: new ones go last.
inline constexpr LaserShot kLaserShots[] = {
    { 0, "NormalArrow", true, true, 0, L"Arrow", L"arrows" },
    { -1, "FireArrow", true, true, 0, L"Fire arrow", L"fire arrows" },
    { -1, "IceArrow", true, true, 0, L"Ice arrow", L"ice arrows" },
    { -1, "ElectricArrow", true, true, 0, L"Shock arrow", L"shock arrows" },
    { -1, "BombArrow_A", true, true, 0, L"Bomb arrow", L"bomb arrows" },
    { 50, "GuardianBeam", false, false, 0, L"Guardian beam", L"the beam of the Guardians" },
    { 500, "AncientArrow", true, false, 0, L"Ancient arrow", L"ancient arrows" },
    { 1000, "BrightArrow", true, false, 0, L"Light arrow", L"the arrows of the Bow of Light" },
    { -1, "FireRodLv2Fire", false, true, 60, L"Meteor rod", L"the fireballs of a Meteor Rod" },
    { -1, "IceRodLv2Ice", false, true, 60, L"Blizzard rod", L"the ice of a Blizzard Rod" },
    { -1, "ThunderRodLv2Thunder", false, true, 60, L"Thunderstorm rod", L"the lightning of a Thunderstorm Rod" },
    { -1, "FldObj_GoronCannonBall_YunBo", false, false, 80, L"Yunobo", L"Yunobo, rolled into a ball", true, 0.7f },
    { -1, "Weapon_Sword_009", false, true, 0, L"Boomerang", L"Lizal Tri-Boomerangs, which circle the drone", true, 0, true }, // the strongest one of the game
};
inline constexpr int kLaserShotCount = static_cast<int>(std::size(kLaserShots));

// chosen: 0 = its power decides, else 1 + a place in the list
inline const LaserShot& laserShotOf(int power, int chosen = 0) {
    if (chosen > 0 && chosen <= kLaserShotCount) return kLaserShots[chosen - 1];
    const LaserShot* best = &kLaserShots[0];
    for (const LaserShot& shot : kLaserShots) if (shot.from >= 0 && power >= shot.from) best = &shot;
    return *best;
}

// How to throw something the game lets fall, so that it goes through what is `distance` m away. Further than it can
// fly in a straight enough line, it falls short.
inline Vec3 throwAt(Vec3 ahead, float speed, float distance, float drag = 0) {
    constexpr float kGravity = 29.4f, kLongest = 1.2f; // m/s2 as measured in the game, s
    if (drag <= 0) return ahead * speed + Vec3{ 0, kGravity * 0.5f * std::min(distance / speed, kLongest), 0 };
    const float reached = std::min(distance * drag / speed, 1 - std::exp(-drag * kLongest)); // of what it could ever fly
    if (reached < 0.001f) return ahead * speed;
    return ahead * speed + Vec3{ 0, kGravity / drag * (-std::log(1 - reached) / reached - 1), 0 };
}
