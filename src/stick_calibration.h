#pragma once
#include <algorithm>
#include <cmath>

#include "drone.h"

// Some pads don't reach full travel, or not equally in both directions. This keeps what each half of
// each axis really reaches and stretches it back to 1.
class StickCalibration {
public:
    static constexpr int kHalves = 8; // throttle up/down, yaw right/left, pitch forward/back, roll right/left
    // Smaller than that during a calibration, the direction wasn't tried: the old value is kept.
    static constexpr float kLeastTravel = 0.3f;

    void begin() { std::fill(m_peak, m_peak + kHalves, 0.0f); }

    void sample(const Sticks& s) {
        const float v[4] = { s.throttle, s.yaw, s.pitch, s.roll };
        for (int i = 0; i < 4; ++i) {
            if (std::isfinite(v[i])) {
                float& peak = m_peak[i * 2 + (v[i] < 0)];
                peak = std::max(peak, std::fabs(v[i]));
            }
        }
    }

    // How far each half went since begin()
    float peak(int half) const { return m_peak[half]; }
    bool complete() const { return *std::min_element(m_peak, m_peak + kHalves) >= kLeastTravel; }

    void end() {
        for (int i = 0; i < kHalves; ++i) {
            // A little less than the peak, so full deflection is easy to hold.
            if (m_peak[i] >= kLeastTravel) setTravel(i, m_peak[i] * 0.98f);
        }
    }

    void reset() { std::fill(m_travel, m_travel + kHalves, 1.0f); }

    Sticks apply(const Sticks& s) const {
        return { half(s.throttle, 0), half(s.yaw, 1), half(s.pitch, 2), half(s.roll, 3) };
    }

    bool calibrated() const { return std::any_of(m_travel, m_travel + kHalves, [](float t) { return t != 1; }); }
    float travel(int half) const { return m_travel[half]; }
    void setTravel(int half, float value) {
        if (std::isfinite(value)) m_travel[half] = std::clamp(value, kLeastTravel * 0.9f, 1.0f);
    }

private:
    float half(float v, int axis) const {
        return std::isfinite(v) ? std::clamp(v / m_travel[axis * 2 + (v < 0)], -1.0f, 1.0f) : 0.0f;
    }

    float m_travel[kHalves] = { 1, 1, 1, 1, 1, 1, 1, 1 };
    float m_peak[kHalves] = {};
};
