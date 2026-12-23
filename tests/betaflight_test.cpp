// Flies every drone with the real Betaflight, through the same code as in the game.
#include <algorithm>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <thread>

#include "betaflight.h"

static int s_failures = 0;
static void check(bool ok, const char* what) {
    std::printf("%s %s\n", ok ? "ok  " : "FAIL", what);
    if (!ok) ++s_failures;
}

static void print(const char* format, ...) {
    va_list args;
    va_start(args, format);
    std::vprintf(format, args);
    va_end(args);
    std::printf("\n");
}

static float s_ground = -1e9f;
static float s_wall = -1e9f; // solid where z is below

static void step(Drone& d, const Sticks& in, float dt = 1 / 60.0f) {
    d.beginStep(in, dt);
    Ray ray;
    while (d.nextRay(ray)) {
        const float down = ray.delta.y < 0 ? (s_ground - ray.from.y) / ray.delta.y : 2;
        const float ahead = ray.delta.z < 0 ? (s_wall - ray.from.z) / ray.delta.z : 2;
        const float share = std::min(down < 0 ? 2 : down, ahead < 0 ? 2 : ahead);
        d.rayResult(share <= 1, ray.from + ray.delta * share);
    }
}

static void fly(Drone& d, const Sticks& in, float seconds) {
    for (float t = 0; t < seconds; t += 1 / 60.0f) step(d, in);
}

static float tilt(const Drone& d) { return std::acos(std::clamp(d.pose().up.y, -1.0f, 1.0f)) * 57.2958f; }

int testBetaflight() {
    static Betaflight betaflight; // its thread and libfpv last until the end
    betaflight.start(LIBFPV_DIR L"\\libfpv.dll", BETAFLIGHT_TEST_DATA, print);
    for (int i = 0; i < 200 && !betaflight.ready() && !betaflight.failed(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(50));
    check(betaflight.ready(), "Betaflight starts");
    if (!betaflight.ready()) return s_failures;

    bool flown = true, hovers = true, sticks = true, slows = true, acro = true, lands = true, bounces = true, placed = true;
    for (int i = 0; i < static_cast<int>(Model::Count); ++i) {
        if (kAirframes[i].assisted) continue; // it flies itself
        const auto start = [&](FlightMode mode = FlightMode::Angle) {
            Drone d;
            d.choose(static_cast<Model>(i));
            d.pilot = &betaflight;
            d.mode = mode;
            d.maxTilt = 50;
            d.spawn(DronePose::lookingAt({}, { 0, 0, -1 }));
            return d;
        };
        s_ground = s_wall = -1e9f;
        Drone d = start();
        fly(d, {}, 5);
        const float drift = length(d.pose().pos);
        flown = flown && d.piloted();
        hovers = hovers && drift < 1 && tilt(d) < 5;

        d = start();
        fly(d, { 0, 0, 1, 0 }, 1);
        const bool ahead = d.velocity().z < -2 && std::fabs(tilt(d) - 50) < 8;
        d = start();
        fly(d, { 0, 0, 0, 1 }, 1);
        const bool aside = d.velocity().x > 2;
        d = start();
        fly(d, { 0, 1, 0, 0 }, 0.4f);
        sticks = sticks && ahead && aside && d.pose().fwd.x > 0.2f;

        // Thrown ahead at 108 km/h, sticks released
        d = start();
        fly(d, {}, 0.5f);
        d.strike({ 0, 0, -30 / std::clamp(std::sqrt(0.65f / d.frame().mass), 0.8f, 1.7f) }, {});
        d.recover();
        placed = placed && length(d.velocity()) < 0.01f;
        Drone own = start();
        own.pilot = nullptr;
        own.maxTilt = 50;
        float real = 0, simple = 0;
        for (Drone* one : { &d, &own }) { // from full speed ahead to a third of it
            fly(*one, { 0, 0, 1, 0 }, 6);
            fly(*one, {}, 0.4f); // level again
            const float from = std::fabs(one->velocity().z);
            float& time = one == &d ? real : simple;
            while (std::fabs(one->velocity().z) > from / 3 && time < 20) { step(*one, {}); time += 1 / 60.0f; }
        }
        slows = slows && real < 4 && simple < real * 1.7f && simple > real * 0.5f;

        d = start(FlightMode::Acro);
        fly(d, { 0, 0, 0.5f, 0 }, 0.4f);
        const float leant = tilt(d);
        fly(d, {}, 1);
        acro = acro && leant > 15 && std::fabs(tilt(d) - leant) < 10;
        const float kept = tilt(d);
        d = start(FlightMode::Acro);
        fly(d, { 0, 0, 0, 1 }, 0.4f);
        const Vec3 before = d.pose().up;
        step(d, { 0, 0, 0, 1 });
        const float rate = std::acos(std::clamp(dot(before, d.pose().up), -1.0f, 1.0f)) * 57.2958f * 60;
        acro = acro && std::fabs(rate - 550) < 60;

        // Down on the ground, then away from it again
        s_ground = -3;
        d = start();
        float lowest = 0;
        for (int k = 0; k < 240; ++k) { step(d, { -1, 0, 0, 0 }); lowest = std::min(lowest, d.pose().pos.y); }
        const bool still = length(d.velocity()) < 0.5f && tilt(d) < 10;
        fly(d, { 0.6f, 0, 0, 0 }, 1);
        lands = lands && lowest > -3 + d.frame().radius * 0.35f && still && d.pose().pos.y > -2;

        // Into a wall, both kinds of collisions
        s_ground = -1e9f;
        s_wall = -12;
        for (bool realistic : { false, true }) {
            d = start();
            d.realistic = realistic;
            float deepest = 0, hardest = 0;
            for (int k = 0; k < 480; ++k) {
                step(d, { 0, 0, k < 240 ? 1.0f : 0.0f, 0 });
                deepest = std::min(deepest, d.pose().pos.z);
                hardest = std::max(hardest, d.impactSpeed());
            }
            bounces = bounces && hardest > 2 && deepest > -12 + d.frame().radius * 0.35f && tilt(d) < 8 && d.piloted();
        }
        s_wall = -1e9f;
        std::printf("Betaflight %-17ls hover drift %.2f m, 3 times slower in %.1f s (simple model: %.1f), acro %.0f deg kept %.0f, %.0f deg/s\n",
            d.frame().name, drift, real, simple, leant, kept, rate);
    }
    check(flown, "Betaflight flies them, not the simple model");
    check(hovers, "every drone holds its height with centred sticks");
    check(sticks, "the sticks go the right way");
    check(slows, "the air slows them down, the simple model about as much");
    check(acro, "acro keeps its attitude and turns as fast as asked");
    check(lands, "lands, stays there and takes off again");
    check(bounces, "stopped by a wall, then flies on with Betaflight");
    check(placed, "recover stops it");

    Drone d;
    d.pilot = &betaflight;
    d.spawn({});
    d.realThrottle = true;
    fly(d, { 1, 0, 0, 0 }, 1);
    const float up = d.velocity().y;
    fly(d, { -1, 0, 0, 0 }, 6);
    check(up > 10 && d.velocity().y < -8, "real throttle: full power, then it falls");
    d.recover();
    d.air.wind = { 10, 0, 0 };
    fly(d, {}, 3);
    check(d.velocity().x > 5, "the wind carries it");
    d.air = {};
    d.recover();
    fly(d, {}, 1);
    float worst = 0;
    const auto begin = std::chrono::steady_clock::now();
    for (int i = 0; i < 300; ++i) {
        const auto from = std::chrono::steady_clock::now();
        step(d, { 0.1f, 0.2f, 0.3f, 0.1f });
        worst = std::max(worst, std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - from).count());
    }
    const float mean = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - begin).count() / 300;
    std::printf("Betaflight costs %.2f ms per picture, at worst %.2f\n", mean, worst);
    check(mean < 4, "fast enough for 60 pictures per second");
    d.choose(Model::CameraDrone);
    fly(d, {}, 4);
    check(!d.piloted() && std::fabs(d.velocity().y) < 1, "the camera drone still flies itself");
    return s_failures;
}
