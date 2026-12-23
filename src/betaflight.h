#pragma once
#include <atomic>
#include <string>

#include "drone.h"

// Flies the drone with the real Betaflight firmware and libfpv's flight model. libfpv only sees an
// empty sky: collisions stay ours, it is told the speed that is left after them.
class Betaflight : public Pilot {
public:
    using Log = void (*)(const char* format, ...);

    // Loads libfpv and starts its server in the background: takes about half a second.
    void start(std::wstring library, std::wstring dataFolder, Log log);
    bool ready() const { return m_state == State::Ready; }
    bool failed() const { return m_state == State::Failed; }

    bool step(const Drone& drone, const Sticks& sticks, float dt, Motion& motion) override;

private:
    enum class State { Off, Starting, Ready, Failed };

    void load(const std::wstring& library, const std::wstring& dataFolder);
    bool choose(const Drone& drone);
    void configure(const Drone& drone);
    float throttle(const Sticks& sticks, const Drone& drone, const Motion& motion) const;
    void give(const Sticks& sticks, float throttle, bool level, bool armed = true);
    bool run(void* drone, float seconds);
    bool arm(void* created);
    void place(const Motion& motion, float throttle);

    std::atomic<State> m_state = State::Off;
    Log m_log = nullptr;
    void* m_drone = nullptr; // fpv_drone
    const Airframe* m_frame = nullptr;
    int m_rate = 0, m_tilt = 0; // as Betaflight knows them
    Motion m_last;              // what it gave last
    bool m_placed = false;
};
