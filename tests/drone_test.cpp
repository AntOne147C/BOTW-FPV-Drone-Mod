// Flies the drone in a simple world: checks that it behaves like a quad and never goes through things.
#include <algorithm>
#include <cstdio>
#include <vector>

#include "drone.h"
#include "link_follower.h"
#include "strike.h"

struct Plane { Vec3 normal; float offset; }; // solid where dot(normal, p) < offset
struct Pole { float x, z, radius; };         // vertical, endless
struct World { std::vector<Plane> planes; std::vector<Pole> poles; };

static bool cast(const World& world, const Ray& ray, Vec3& hit) {
    float best = 2;
    for (const Plane& p : world.planes) {
        const float start = dot(p.normal, ray.from) - p.offset;
        const float speed = dot(p.normal, ray.delta);
        if (start >= 0 && speed < 0 && -start / speed < best) best = -start / speed;
    }
    for (const Pole& p : world.poles) {
        const float ox = ray.from.x - p.x, oz = ray.from.z - p.z;
        const float a = ray.delta.x * ray.delta.x + ray.delta.z * ray.delta.z;
        const float b = ox * ray.delta.x + oz * ray.delta.z;
        const float c = ox * ox + oz * oz - p.radius * p.radius;
        const float disc = b * b - a * c;
        if (c < 0 || a < 1e-12f || disc < 0) continue;
        const float t = (-b - std::sqrt(disc)) / a;
        if (t >= 0 && t < best) best = t;
    }
    if (best > 1) return false;
    hit = ray.from + ray.delta * best;
    return true;
}

static int step(Drone& drone, const World& world, const Sticks& in, float dt) {
    int rays = 0;
    drone.beginStep(in, dt);
    Ray ray;
    while (drone.nextRay(ray)) {
        Vec3 hit;
        const bool didHit = cast(world, ray, hit);
        drone.rayResult(didHit, hit);
        if (++rays > 100) break;
    }
    return rays;
}

static int s_failures = 0;
static void check(bool ok, const char* what) {
    if (what || !ok) std::printf("%s %s\n", ok ? "ok  " : "FAIL", what ? what : "?");
    if (!ok) ++s_failures;
}

static Drone hovering(Vec3 pos, FlightMode mode) {
    Drone drone;
    drone.spawn(DronePose::lookingAt(pos, pos + Vec3{ 0, 0, -1 }));
    drone.mode = mode;
    return drone;
}

static void fly(Drone& drone, const World& world, const Sticks& in, float seconds, float dt = 1 / 60.0f) {
    for (float t = 0; t < seconds; t += dt) step(drone, world, in, dt);
}

static float tiltDegrees(const Drone& d) { return std::acos(std::clamp(d.pose().up.y, -1.0f, 1.0f)) * 57.2958f; }

static void testFlight() {
    const World air;
    for (FlightMode mode : { FlightMode::Angle, FlightMode::Acro }) {
        Drone d = hovering({}, mode);
        fly(d, air, {}, 10);
        std::printf("hover 10 s: drift %.2f m\n", length(d.pose().pos));
        check(length(d.pose().pos) < 0.5f, "hovers with centred sticks");
    }

    Sticks in;
    Drone d = hovering({}, FlightMode::Angle);
    in.pitch = 1;
    fly(d, air, in, 1);
    check(d.pose().fwd.y < -0.5f && d.velocity().z < -3, "stick forward: nose down and forward");
    check(tiltDegrees(d) < 60, "angle mode limits the tilt");
    const float cruise = length(d.velocity());
    fly(d, air, {}, 0.7f);
    check(tiltDegrees(d) < 5, "levels itself when released");
    check(length(d.velocity()) > cruise * 0.5f, "keeps its momentum, it doesn't stop like a camera");

    d = hovering({}, FlightMode::Angle);
    in = {};
    in.roll = 1;
    fly(d, air, in, 1);
    check(d.pose().right().y < -0.5f && d.velocity().x > 3, "roll right: leans and goes right");

    d = hovering({}, FlightMode::Angle);
    in = {};
    in.pitch = 0.6f;
    in.yaw = 1;
    fly(d, air, in, 5);
    check(std::fabs(d.pose().right().y) < 0.12f, "turning while tilted doesn't roll it over");
    d = hovering({}, FlightMode::Angle);
    in.pitch = 0;
    fly(d, air, in, 0.3f);
    check(d.pose().fwd.x > 0.2f, "yaw turns right");

    // Acro keeps its attitude, and a full stick roll is quick.
    d = hovering({}, FlightMode::Acro);
    in = {};
    in.pitch = 0.5f;
    fly(d, air, in, 0.4f);
    const float tilt = tiltDegrees(d);
    fly(d, air, {}, 1);
    std::printf("acro: tilt %.0f deg, %.0f deg 1 s after release\n", tilt, tiltDegrees(d));
    check(tilt > 20 && std::fabs(tiltDegrees(d) - tilt) < 8, "acro holds its attitude");
    d = hovering({}, FlightMode::Acro);
    in = {};
    in.roll = 1;
    float turned = 0, time = 0;
    Vec3 last = d.pose().up;
    while (turned < 360 && time < 5) {
        step(d, air, in, 1 / 120.0f);
        turned += std::acos(std::clamp(dot(last, d.pose().up), -1.0f, 1.0f)) * 57.2958f;
        last = d.pose().up;
        time += 1 / 120.0f;
    }
    std::printf("acro: full roll in %.2f s\n", time);
    check(time > 0.5f && time < 1.0f, "a full roll takes about 0.7 s");

    // Performance
    d = hovering({}, FlightMode::Angle);
    in = {};
    in.throttle = 1;
    float climb = 0;
    for (int i = 0; i < 300; ++i) { step(d, air, in, 1 / 60.0f); climb = std::max(climb, d.velocity().y); }
    d = hovering({}, FlightMode::Angle);
    in.throttle = -1;
    fly(d, air, in, 10);
    const float fall = -d.velocity().y;
    float best = 0;
    for (float angle = 40; angle < 88; angle += 2) {
        Drone racer = hovering({}, FlightMode::Acro);
        DronePose view = racer.pose();
        // pitch down by hand, then hold
        Sticks nose;
        nose.pitch = 0.3f;
        while (tiltDegrees(racer) < angle) step(racer, air, nose, 1 / 240.0f);
        nose = {};
        nose.throttle = 1;
        fly(racer, air, nose, 8);
        if (std::fabs(racer.velocity().y) < 12) best = std::max(best, std::hypot(racer.velocity().x, racer.velocity().z));
        (void)view;
    }
    std::printf("climb %.0f km/h, free fall %.0f km/h, level flight %.0f km/h\n", climb * 3.6f, fall * 3.6f, best * 3.6f);
    check(climb > 25 && climb < 55, "climb speed of a freestyle quad");
    check(fall > 15 && fall < 35, "free fall speed");
    check(best > 30 && best < 50, "top speed around 110 to 180 km/h");

    // The same flight whatever the frame rate.
    Vec3 ends[3];
    const float rates[3] = { 30, 60, 120 };
    for (int r = 0; r < 3; ++r) {
        d = hovering({}, FlightMode::Acro);
        for (int i = 0; i < static_cast<int>(rates[r] * 3); ++i) {
            const float t = i / rates[r];
            Sticks s;
            s.throttle = 0.2f;
            s.pitch = t < 1 ? 0.3f : 0;
            s.yaw = t >= 1 && t < 2 ? 0.4f : 0;
            step(d, air, s, 1 / rates[r]);
        }
        ends[r] = d.pose().pos;
    }
    std::printf("30/60/120 fps: %.2f %.2f m apart after %.0f m\n", length(ends[0] - ends[2]), length(ends[1] - ends[2]), length(ends[2]));
    check(length(ends[0] - ends[2]) < 0.05f * length(ends[2]), "frame rate doesn't change the flight");

    // Axes stay clean after a long tumble; the camera looks above the nose.
    d = hovering({}, FlightMode::Acro);
    in = {};
    in.pitch = in.roll = in.yaw = 0.8f;
    fly(d, air, in, 60);
    check(std::fabs(dot(d.pose().fwd, d.pose().up)) < 1e-3f && std::fabs(length(d.pose().up) - 1) < 1e-3f, "axes stay perpendicular");
    d.recover();
    check(tiltDegrees(d) < 0.1f && length(d.velocity()) < 0.01f, "recover levels and stops it");
    check(d.cameraPose().fwd.y > 0.3f && std::fabs(d.cameraPose().right().y) < 1e-3f, "camera is tilted up");
}

static void testCollisions() {
    const World room{ {
        { { 0, 1, 0 }, 0 },                              // ground
        { { 0, 0, 1 }, -20 },                            // wall ahead
        { normalize(Vec3{ -1, 1, 0 }), -10 },            // slope on the right
    }, {} };
    const auto clearance = [&](Vec3 p) {
        float c = 1e9f;
        for (const Plane& w : room.planes) c = std::min(c, dot(w.normal, p) - w.offset);
        return c;
    };
    unsigned seed = 1;
    const auto random = [&] { seed = seed * 1664525u + 1013904223u; return static_cast<float>(seed >> 8 & 0xFFFF) / 32767.5f - 1; };
    for (float dt : { 1 / 30.0f, 1 / 60.0f, 1 / 120.0f, 0.05f }) {
        // Straight into the wall at speed.
        Drone d = hovering({ 0, 5, 0 }, FlightMode::Angle);
        Sticks in;
        in.pitch = 1;
        in.throttle = 0.3f;
        float worst = 1e9f, impact = 0, rebound = 0;
        int rays = 0;
        for (float t = 0; t < 4; t += dt) {
            rays = std::max(rays, step(d, room, in, dt));
            worst = std::min(worst, clearance(d.pose().pos));
            if (d.impactSpeed() > impact) rebound = d.velocity().z;
            impact = std::max(impact, d.impactSpeed());
        }
        check(impact > 8 && rebound > 1, "hits the wall and bounces back");
        // Then random sticks for a minute: crashes everywhere.
        for (float t = 0; t < 60; t += dt) {
            if (std::fmod(t, 0.5f) < dt) in = { random(), random(), random(), random() };
            d.mode = std::fmod(t, 20.0f) < 10 ? FlightMode::Acro : FlightMode::Angle;
            rays = std::max(rays, step(d, room, in, dt));
            worst = std::min(worst, clearance(d.pose().pos));
            impact = std::max(impact, d.impactSpeed());
        }
        std::printf("dt %.4f: impact up to %.0f m/s, min clearance %.3f, max rays %d\n", dt, impact, worst, rays);
        check(worst > 0.08f, "never goes through a surface");
        check(rays <= 27, "ray count stays bounded");
    }

    // Motors cut: falls, bounces a little, then lies still.
    Drone d = hovering({ 0, 5, 0 }, FlightMode::Angle);
    Sticks cut;
    cut.throttle = -1;
    float highest = 0;
    bool landed = false;
    for (int i = 0; i < 600; ++i) {
        step(d, room, cut, 1 / 60.0f);
        landed |= d.impactSpeed() > 1;
        if (landed) highest = std::max(highest, d.pose().pos.y);
    }
    std::printf("dropped from 5 m: rebounds to %.2f m, ends at %.2f m, %.2f m/s\n", highest, d.pose().pos.y, length(d.velocity()));
    check(landed && highest < 2 && d.pose().pos.y < 0.3f && length(d.velocity()) < 0.3f, "falls and comes to rest");
    Sticks up;
    up.throttle = 0.6f;
    fly(d, room, up, 1);
    check(d.pose().pos.y > 3, "takes off again");

    // Thin things: a 6 cm pole, passed at every small offset.
    int touched = 0, through = 0;
    for (int i = 0; i <= 20; ++i) {
        const float x = -0.2f + 0.02f * i;
        const World poles{ {}, { { x, -10, 0.03f } } };
        Drone p = hovering({}, FlightMode::Angle);
        Sticks go;
        go.pitch = 1;
        bool hit = false;
        for (int f = 0; f < 240; ++f) {
            const Vec3 before = p.pose().pos;
            step(p, poles, go, 1 / 60.0f);
            hit |= p.impactSpeed() > 1;
            if (!hit && before.z > -10 && p.pose().pos.z < -10) ++through;
        }
        touched += hit;
    }
    std::printf("thin pole: touched %d of 21, slipped through %d\n", touched, through);
    check(touched >= 9, "thin poles in the way are hit");
}

// Largest turn of the drone in degrees, height lost, and time until it is level and under control again.
struct Tumble { float turned = 0, lost = 0, regained = 0, rebound = 0; };

static Tumble crashInto(Vec3 normal, float speed, bool realistic, float dt = 1 / 60.0f) {
    const World world{ { { normal, -5 }, { { 0, 1, 0 }, -60 } }, {} };
    Drone d = hovering({}, FlightMode::Angle);
    d.realistic = realistic;
    Sticks in;
    in.pitch = 1;
    float time = 0;
    while (d.impactSpeed() < 1 && time < 20) { // until it touches, flying forward
        if (-d.velocity().z > speed) in.pitch = 0;
        step(d, world, in, dt);
        time += dt;
    }
    Tumble out;
    const float height = d.pose().pos.y;
    Vec3 last = d.pose().up, lastFwd = d.pose().fwd;
    for (float t = 0; t < 6; t += dt) {
        step(d, world, {}, dt);
        const auto between = [](Vec3 a, Vec3 b) { return std::acos(std::clamp(dot(a, b), -1.0f, 1.0f)) * 57.2958f; };
        out.turned += std::max(between(last, d.pose().up), between(lastFwd, d.pose().fwd));
        last = d.pose().up;
        lastFwd = d.pose().fwd;
        out.lost = std::max(out.lost, height - d.pose().pos.y);
        out.rebound = std::max(out.rebound, d.velocity().z);
        if (tiltDegrees(d) > 10) out.regained = t;
    }
    return out;
}

static void testRealisticCrashes() {
    const Vec3 wall{ 0, 0, 1 }, slope = normalize(Vec3{ 0.6f, 0.4f, 1 });
    for (Vec3 normal : { wall, slope }) {
        const Tumble simple = crashInto(normal, 15, false), real = crashInto(normal, 15, true), slow = crashInto(normal, 4, true);
        std::printf("crash at 15 m/s: simple turns %.0f deg, falls %.1f m, level after %.1f s | realistic %.0f deg, %.1f m, %.1f s, rebound %.1f m/s | at 4 m/s %.0f deg, %.1f m, %.1f s\n",
            simple.turned, simple.lost, simple.regained, real.turned, real.lost, real.regained, real.rebound, slow.turned, slow.lost, slow.regained);
        check(real.turned > simple.turned * 1.5f && real.turned > 250, "a realistic crash makes it tumble");
        check(real.lost > simple.lost + 2 && real.lost < 40, "and fall");
        check(real.regained > 0.8f && real.regained < 3.5f, "then it can be flown again");
        check(slow.turned < real.turned * 0.7f && slow.regained < real.regained, "a light touch is easier to save");
    }
    const Tumble a = crashInto(slope, 15, true, 1 / 30.0f), b = crashInto(slope, 15, true, 1 / 120.0f);
    std::printf("same crash at 30 and 120 fps: %.0f and %.0f deg, %.1f and %.1f m\n", a.turned, b.turned, a.lost, b.lost);

    // Crashes everywhere, for a minute at each frame rate: never through a surface, never faster than it came.
    const World room{ { { { 0, 1, 0 }, 0 }, { { 0, 0, 1 }, -20 }, { normalize(Vec3{ -1, 1, 0 }), -10 }, { { 1, 0, 0 }, -20 }, { { 0, 0, -1 }, -20 } }, {} };
    unsigned seed = 7;
    const auto random = [&] { seed = seed * 1664525u + 1013904223u; return static_cast<float>(seed >> 8 & 0xFFFF) / 32767.5f - 1; };
    for (float dt : { 1 / 30.0f, 1 / 60.0f, 1 / 120.0f }) {
        Drone d = hovering({ 0, 5, 0 }, FlightMode::Angle);
        d.realistic = true;
        Sticks in;
        float worst = 1e9f, gained = 0;
        for (float t = 0; t < 60; t += dt) {
            if (std::fmod(t, 0.7f) < dt) in = { random(), random(), random(), random() };
            if (std::fmod(t, 3.0f) < dt) d.strike({ random() * 25, random() * 25, random() * 25 }, { random() * 0.2f, random() * 0.2f, random() * 0.2f });
            const float before = length(d.velocity());
            step(d, room, in, dt);
            if (d.impactSpeed() > 0) gained = std::max(gained, length(d.velocity()) - before - 90 * dt);
            for (const Plane& p : room.planes) worst = std::min(worst, dot(p.normal, d.pose().pos) - p.offset);
        }
        std::printf("realistic, dt %.4f: min clearance %.3f\n", dt, worst);
        check(worst > 0.08f && gained < 0.5f, "stays outside of surfaces, a crash never adds speed");
    }

    // Dropped tilted with the motors cut, it ends flat on the ground and still, then takes off.
    Drone d = hovering({ 0, 4, 0 }, FlightMode::Acro);
    d.realistic = true;
    d.strike({ 3, 0, 1 }, { 0.1f, 0, 0.05f });
    Sticks cut;
    cut.throttle = -1;
    fly(d, room, cut, 8);
    const Vec3 rest = d.pose().up;
    std::printf("dropped: ends %.0f deg from level, %.2f m/s, height %.2f\n", tiltDegrees(d), length(d.velocity()), d.pose().pos.y);
    check(std::fabs(rest.y) > 0.9f && length(d.velocity()) < 0.3f && d.pose().pos.y < 0.3f, "comes to rest flat, on one side or the other");
    d.recover();
    Sticks up;
    up.throttle = 0.6f;
    fly(d, room, up, 1);
    check(d.pose().pos.y > 3, "and takes off again");
}

static void testStrikes() {
    // A club of 0.9 m swung around a shoulder at 1.2 m, by a Bokoblin standing 1.5 m away.
    const Box club{ { -0.28f, -0.2f, -0.3f }, { 0.28f, 0.25f, 1.38f } }, arrow{ { -0.03f, -0.05f, -0.09f }, { 0.05f, 0.05f, 0.86f } };
    const auto swing = [](float angle) {
        Placement p;
        p.axes[2] = { std::sin(angle), 0, -std::cos(angle) };
        p.axes[1] = { 0, 1, 0 };
        p.axes[0] = cross(p.axes[1], p.axes[2]);
        p.pos = Vec3{ 0, 0, 1.5f } + p.axes[2] * 0.5f;
        return p;
    };
    for (float dt : { 1 / 30.0f, 1 / 60.0f, 1 / 120.0f }) {
        int hits = 0;
        Hit hit, first;
        for (float a = -1.5f; a < 1.5f; a += 12 * dt) { // 12 rad/s
            if (sweptHit(swing(a), swing(a + 12 * dt), club, {}, {}, 0.2f, dt, hit) && hits++ == 0) first = hit;
        }
        check(hits > 0 && first.velocity.x > 8, "a swung club touches the drone, and pushes it the right way");
        bool far = false;
        for (float a = -1.5f; a < 1.5f; a += 12 * dt) far |= sweptHit(swing(a), swing(a + 12 * dt), club, { 0, 0, -1.5f }, { 0, 0, -1.5f }, 0.2f, dt, hit);
        check(!far, "but not out of reach");
        // An arrow at 60 m/s goes 2 m per frame at 30 fps: it mustn't jump over the drone.
        const auto flying = [](float z, float x) { Placement p; p.axes[0] = { 1, 0, 0 }; p.axes[1] = { 0, 1, 0 }; p.axes[2] = { 0, 0, 1 }; p.pos = { x, 0, z }; return p; };
        int centre = 0, beside = 0;
        for (float z = -10; z < 10; z += 60 * dt) {
            centre += sweptHit(flying(z, 0.1f), flying(z + 60 * dt, 0.1f), arrow, {}, {}, 0.2f, dt, hit);
            beside += sweptHit(flying(z, 0.4f), flying(z + 60 * dt, 0.4f), arrow, {}, {}, 0.2f, dt, hit);
        }
        check(centre > 0 && beside == 0, "arrows hit or miss, whatever the frame rate");
    }
    check(length(pushOf(Attack::Blade, { 15, 0, 0 })) > 14 && length(pushOf(Attack::Arrow, { 60, 0, 0 })) > 10, "blows are hard");
    check(ramDamage(0.65f, 3) == 0 && ramDamage(0.65f, 15) >= 2 && ramDamage(0.65f, 42) >= 13 && ramDamage(0.025f, 15) == 1 && ramDamage(0.95f, 400) == 30,
        "ramming hurts more when fast and heavy");

    Drone d = hovering({}, FlightMode::Angle);
    d.realistic = true;
    d.strike(pushOf(Attack::Blade, { 15, 0, 0 }), { -0.15f, 0.05f, 0 });
    float turned = 0, away = 0, lowest = 0;
    Vec3 last = d.pose().up;
    for (int i = 0; i < 60 * 4; ++i) {
        step(d, {}, {}, 1 / 60.0f);
        turned += std::acos(std::clamp(dot(last, d.pose().up), -1.0f, 1.0f)) * 57.2958f;
        last = d.pose().up;
        away = std::max(away, d.pose().pos.x);
        lowest = std::min(lowest, d.pose().pos.y);
    }
    std::printf("club: thrown %.0f m away, turns %.0f deg, falls %.1f m\n", away, turned, -lowest);
    check(away > 8 && turned > 360 && lowest < -3 && tiltDegrees(d) < 10, "a blow throws it away tumbling, then it can be saved");
}

static void testArea() {
    // Numbers from the flight that got the game stuck when crossing x = -500.
    const FlightArea area = FlightArea::around({ -1024.6f, 252.6f, 1800.8f });
    check(area.maxX < -500 && area.minX > -2000 && area.maxZ < 2500 && area.minZ > 1000, "area stays within the neighbouring cells");
    Drone d;
    d.spawn(DronePose::lookingAt({ -595.7f, 202.8f, 1777 }, { -500, 202.8f, 1777 }));
    Sticks in;
    in.pitch = 1;
    bool held = false;
    float maxX = -1e9f;
    for (int i = 0; i < 900; ++i) {
        step(d, {}, in, 1 / 60.0f);
        held = d.keepInside(area);
        maxX = std::max(maxX, d.pose().pos.x);
    }
    check(held && maxX < -505, "is held before the dangerous border");
    in.pitch = -1;
    for (int i = 0; i < 180; ++i) {
        step(d, {}, in, 1 / 60.0f);
        held = d.keepInside(area);
    }
    check(!held && d.pose().pos.x < -515, "can fly back from the border");
}

static void testFollower() {
    // Link follows: a long flight over ground with a hole in it, Link moving with the delay the game has.
    {
        Vec3 pos{ -1023, 254, 1794 }; // the drone, at 144 km/h
        LinkFollower follower;
        Vec3 linkPos{ -1024, 252, 1794 }, pending = linkPos;
        follower.takeOff(linkPos);
        int moves = 0, sinceMove = 0;
        float farthest = 0;
        bool onGround = true, heldOnce = false;
        const auto groundAt = [](float x) { return 200 + 20 * std::sin(x * 0.01f); };
        for (int i = 0; i < 60 * 120; ++i) {
            if (++sinceMove == 3) linkPos = pending; // the actor follows its body a few frames later
            pos.x += 40 / 60.0f;
            heldOnce |= FlightArea::around(linkPos).clamp(pos).x != pos.x;
            follower.beginStep(linkPos, pos, 1 / 60.0f);
            Ray ray;
            while (follower.nextRay(ray)) {
                const bool hole = ray.from.x > 0 && ray.from.x < 200;
                const Vec3 hit{ ray.from.x, groundAt(ray.from.x), ray.from.z };
                follower.rayResult(!hole && hit.y > ray.from.y + ray.delta.y, hit);
            }
            Vec3 feet;
            if (follower.takeMove(feet)) {
                pending = feet;
                sinceMove = 0;
                ++moves;
                onGround = onGround && std::fabs(feet.y - groundAt(feet.x)) < 0.2f && !(feet.x > 0 && feet.x < 200);
            }
            farthest = std::max(farthest, std::fabs(pos.x - linkPos.x));
        }
        std::printf("follow: drone at x %.0f, %d moves, farthest from Link %.0f m\n", pos.x, moves, farthest);
        check(!heldOnce && pos.x > 1000, "with Link following, nothing holds the drone");
        check(onGround, "Link is only ever put on the ground");
        check(farthest < 280, "Link never stays far behind");
        check(moves < 100, "Link isn't moved more than needed");

        // Flying back over the starting place puts Link back on it, once, and he can leave again.
        const Vec3 home = follower.home();
        Ray ray;
        Vec3 feet;
        follower.beginStep(linkPos, home + Vec3{ 30, 10, 0 }, 1);
        check(follower.nextRay(ray), "near his place, Link's ground is checked first");
        follower.rayResult(false, {});
        check(!follower.takeMove(feet) && follower.away(), "no ground there yet, Link isn't moved");
        follower.beginStep(linkPos, home + Vec3{ 30, 10, 0 }, 1);
        follower.rayResult(follower.nextRay(ray), home);
        check(follower.takeMove(feet) && length(feet - home) < 0.2f && !follower.away(), "Link is back exactly in his place");
        follower.beginStep(home, home + Vec3{ 50, 10, 0 }, 1);
        check(!follower.nextRay(ray), "Link doesn't hop back and forth at the edge");
        follower.beginStep(home, home + Vec3{ 20, 5, 0 }, 1);
        check(!follower.nextRay(ray) && !follower.away(), "near his place Link stays there, visible");
        follower.hunted();
        follower.beginStep(home, home + Vec3{ 20, 5, 0 }, 1);
        follower.rayResult(follower.nextRay(ray), home + Vec3{ 20, 0, 0 });
        check(follower.takeMove(feet) && follower.away(), "hunted, the drone has Link right below");
        follower.beginStep(home + Vec3{ 20, 0, 0 }, home + Vec3{ 20, 5, 0 }, LinkFollower::kHuntTime);
        follower.beginStep(home + Vec3{ 20, 0, 0 }, home + Vec3{ 20, 5, 0 }, 1);
        follower.rayResult(follower.nextRay(ray), home);
        check(follower.takeMove(feet) && !follower.away(), "the hunt over, Link is back and visible");

        // The drone acts for Link: he stays right under it, even close to where he was.
        follower = {};
        follower.takeOff(home);
        follower.rides = true;
        follower.beginStep(home, home + Vec3{ 1, 2, 0 }, 1);
        const bool below = follower.nextRay(ray);
        follower.rayResult(below, home + Vec3{ 1, 0, 0 });
        check(follower.takeMove(feet) && follower.away() && std::abs(feet.x - home.x - 1) < 0.01f, "Link follows right under the drone that acts for him");
        follower.beginStep(home + Vec3{ 1, 0, 0 }, home + Vec3{ 1.3f, 2, 0 }, 1);
        check(!follower.nextRay(ray), "he doesn't follow every small move");
        follower.beginStep(home + Vec3{ 1, 0, 0 }, home + Vec3{ 9, 20, 0 }, 1);
        check(!follower.nextRay(ray), "he is freer when the drone is high");
    follower = {};
    follower.takeOff(home);
    follower.rides = follower.waits = true;
    follower.beginStep(home, home + Vec3{ 30, 10, 0 }, 1);
    check(!follower.nextRay(ray) && !follower.away(), "Link pilots from his place, seen");
    follower.called = true;
    follower.beginStep(home, home + Vec3{ 5, 3, 0 }, 0.02f);
    check(follower.nextRay(ray), "Link comes at once when the drone holds something of his");
    follower.rayResult(false, {});
    follower.called = false;
    check(!follower.left(home + Vec3{ 2, 3, 2 }) && follower.left(home + Vec3{ 10, 3, 0 }) && follower.left(home + Vec3{ 2, 3, 2 }), "the drone has left the place where it was launched, even when it comes back");
    follower.beginStep(home, home + Vec3{ 30, 2, 0 }, 0.1f, true);
    check(!follower.nextRay(ray), "he stays there when the drone only passes by something to use");
    follower.beginStep(home, home + Vec3{ 30, 2, 0 }, LinkFollower::kNeeded, true);
    follower.rayResult(follower.nextRay(ray), home + Vec3{ 30, 0, 0 });
    check(follower.takeMove(feet) && follower.away() && std::abs(feet.x - home.x - 30) < 0.01f, "the drone needs him, he comes");
    follower.beginStep(home + Vec3{ 30, 0, 0 }, home + Vec3{ 30, 2, 0 }, 1);
    check(!follower.nextRay(ray) && follower.away(), "he waits a little before he goes back");
    follower.beginStep(home + Vec3{ 30, 0, 0 }, home + Vec3{ 30, 2, 0 }, LinkFollower::kIdle);
    follower.rayResult(follower.nextRay(ray), home);
    check(follower.takeMove(feet) && !follower.away() && length(feet - home) < 0.2f, "nothing to use any more, he is back in his place");
    follower.beginStep(home, home + Vec3{ 80, 5, 0 }, 1);
    follower.rayResult(follower.nextRay(ray), home + Vec3{ 80, 0, 0 });
    check(follower.takeMove(feet) && follower.away(), "too far, he comes too");
    follower = {};
    follower.takeOff(home);
    follower.rides = follower.hangs = true;
    const Vec3 spire = home + Vec3{ 3, 20, 0 };
    follower.beginStep(home, spire, 0.02f, true);
    check(!follower.nextRay(ray) && follower.takeMove(feet) && follower.away() && follower.hanging() && length(feet - spire) < 0.01f, "no ground up there, he is held in the air");
    follower.beginStep(spire - Vec3{ 0, 0.1f, 0 }, spire, 0.02f, true);
    check(follower.takeMove(feet), "and doesn't fall");
    follower.slack = 0.9f, follower.climb = 3;
    follower.beginStep(spire + Vec3{ 0.5f, 2, 0 }, spire, 0.02f, true);
    check(!follower.takeMove(feet) && follower.hanging(), "he climbs by himself");
    follower.beginStep(spire - Vec3{ 0, 1.5f, 0 }, spire, 0.02f, true);
    check(follower.takeMove(feet), "he fell from the wall, he is put back there");
    follower.beginStep(spire, spire, 0.02f);
    check(!follower.hanging() && !follower.takeMove(feet), "nothing to use there any more, he isn't held");
    follower = {};
    follower.takeOff(home);
    follower.rides = true;

        // Landing far away: small steps, then held until the ground is loaded.
        follower.beginStep(home, home + Vec3{ 3000, 100, 500 }, 1);
        follower.rayResult(follower.nextRay(ray), home + Vec3{ 3000, 0, 500 });
        follower.takeMove(feet);
        Vec3 last = home + Vec3{ 3000, 100, 500 };
        follower.startReturn(last);
        float longest = 0;
        int frames = 0, heldFrames = 0;
        while (frames < 2000 && follower.beginReturnStep(1 / 60.0f)) {
            ++frames;
            if (follower.nextRay(ray)) follower.rayResult(++heldFrames > 40, home); // ground loads after 40 frames
            check(follower.takeMove(feet), nullptr);
            longest = std::max(longest, length(follower.travelPosition() - last));
            last = follower.travelPosition();
        }
        std::printf("return: %d frames, longest step %.0f m\n", frames, longest);
        check(longest < 101 && length(feet - home) < 0.2f, "Link returns to his place in small steps");
        check(heldFrames >= 50 && !follower.returning() && !follower.away(), "he is only released on loaded ground");
        follower.startReturn(home);
        for (frames = 0; frames < 2000 && follower.beginReturnStep(1 / 60.0f); ++frames) follower.rayResult(false, {});
        check(frames < 700, "the return can't last forever");
    }
}

int testOptions(); // options_test.cpp
int testModels();  // model_test.cpp
int testRadio();   // radio_test.cpp
int testBetaflight(); // betaflight_test.cpp
int testMedia();      // media_test.cpp

int main() {
    testFlight();
    testCollisions();
    testRealisticCrashes();
    testStrikes();
    testArea();
    testFollower();
    s_failures += testOptions();
    s_failures += testModels();
    s_failures += testRadio();
    s_failures += testBetaflight();
    s_failures += testMedia();
    std::printf("%d failure(s)\n", s_failures);
    return s_failures != 0;
}
