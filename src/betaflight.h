#pragma once
#include <atomic>
#include <condition_variable>
#include <mutex>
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
    void prepare(const Drone& drone, const Sticks& sticks, float dt, const Motion& motion) override;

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
    struct Order { Sticks sticks; float power = 0; bool level = false; Vec3 wind; float dt = 0; Motion from; };
    Order orderOf(const Drone& drone, const Sticks& sticks, float dt, const Motion& motion) const;
    bool obey(const Order& order); // the result is in m_last
    void work();
    bool takeAhead(); // was a step worked out ahead? Waits until it is finished

    std::atomic<State> m_state = State::Off;
    Log m_log = nullptr;
    void* m_drone = nullptr; // fpv_drone
    const Airframe* m_frame = nullptr;
    int m_rate = 0, m_tilt = 0; // as Betaflight knows them
    Motion m_last;              // what it gave last
    bool m_placed = false;

    // A step worked out ahead, on a thread of its own. Nothing else uses libfpv meanwhile.
    enum class Ahead { None, Asked, Done };
    std::mutex m_mutex;
    std::condition_variable m_changed;
    Ahead m_ahead = Ahead::None;
    bool m_working = false, m_obeyed = false;
    Order m_order;
    float m_owed = 0; // s, how much longer the last ones really lasted
};
