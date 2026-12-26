#pragma once
#include <algorithm>

#include "vec.h"

// A column of rising air: above a fire, or made by the game (Revali's Gale, flight ranges, shrines...).
struct Updraft {
    Vec3 base, up{ 0, 1, 0 };
    float radius = 0, height = 0; // m
    float speed = 0;              // m/s, in the middle

    // The wind it gives at a place. It fades away on its sides and at the top.
    Vec3 at(Vec3 place) const {
        const Vec3 away = place - base;
        const float along = dot(away, up), aside = length(away - up * along);
        if (!(radius > 0) || !(height > 0) || !(speed > 0) || !isFinite(place)) return {};
        const float side = std::clamp((radius * 1.25f - aside) / (radius * 0.5f), 0.0f, 1.0f);
        const float top = std::clamp((height * 1.2f - along) / (height * 0.4f), 0.0f, 1.0f);
        const float bottom = std::clamp(along + 1.5f, 0.0f, 1.0f); // it may begin a little under the drone
        return up * (speed * side * top * bottom);
    }
};

// Several fires side by side don't blow harder than one.
inline Vec3 strongest(Vec3 a, Vec3 b) { return dot(b, b) > dot(a, a) ? b : a; }

