#pragma once
#include <algorithm>
#include <cmath>

#include "vec.h"

// How the food turns at the end of the beam: up to five things in a ring, one alone in the middle.
struct Platter {
    static constexpr int kMost = 5;
    static constexpr float kWide = 0.26f; // m, how big each of them looks
    static float radius(int count) { return count < 2 ? 0.0f : 0.15f + 0.02f * static_cast<float>(std::min(count, kMost)); }
    // Seen from the end of the beam. turned = rad, time = s
    static Vec3 seat(int i, int count, float turned, float time) {
        const float at = turned + 6.2831853f * static_cast<float>(i) / static_cast<float>(std::max(count, 1)), wide = radius(count);
        return { std::cos(at) * wide, std::sin(time * 2.3f + static_cast<float>(i) * 1.7f) * 0.03f, std::sin(at) * wide };
    }
    static constexpr float kLid = 0.42f;    // m, across the lid the dish is served on
    static constexpr float kServed = 0.62f; // of kWide: they are closer together there
    // On that lid, seen from its middle
    static Vec3 served(int i, int count, float turned) {
        const float at = -turned + 6.2831853f * static_cast<float>(i) / static_cast<float>(std::max(count, 1)), wide = count < 2 ? 0.0f : 0.085f;
        return { std::cos(at) * wide, 0, std::sin(at) * wide };
    }
    // real = m, from one corner to the other
    static float scale(float real) { return std::clamp(kWide / std::max(real, 0.05f), 0.25f, 1.0f); }
};
