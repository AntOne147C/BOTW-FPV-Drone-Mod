#pragma once
#include <algorithm>
#include <cmath>

#include "vec.h"

// The game streams the world around the camera, in what looks like 500 m cells: with Link at
// x = -1024, the ground under him was unloaded as soon as the drone crossed x = -500, two cells away,
// and the game then waited forever for it to come back. So while Link stays behind, the drone has to
// remain in his cell or in one next to it.
struct FlightArea {
    static constexpr float kCell = 500.0f;
    static constexpr float kMargin = 10.0f;

    float minX, maxX, minZ, maxZ;

    static FlightArea around(Vec3 link) {
        const float x = std::floor(link.x / kCell) * kCell;
        const float z = std::floor(link.z / kCell) * kCell;
        return { x - kCell + kMargin, x + 2 * kCell - kMargin, z - kCell + kMargin, z + 2 * kCell - kMargin };
    }

    Vec3 clamp(Vec3 p) const { return { std::clamp(p.x, minX, maxX), p.y, std::clamp(p.z, minZ, maxZ) }; }
};
