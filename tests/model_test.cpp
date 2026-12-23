// Every drone to choose from: does it fly like the real one, and does it look right?
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <string>
#include <vector>

#include "drone_model.h"
#include "drone_view.h"
#include "strike.h"

void saveBmp(const Panel& panel, const char* path); // options_test.cpp

static int s_failures = 0;
static void check(bool ok, const char* what) {
    std::printf("%s %s\n", ok ? "ok  " : "FAIL", what);
    if (!ok) ++s_failures;
}

static void step(Drone& d, const Sticks& in, float dt = 1 / 60.0f, float ground = -1e9f) {
    d.beginStep(in, dt);
    Ray ray;
    while (d.nextRay(ray)) {
        const float end = ray.from.y + ray.delta.y;
        const bool hit = ray.from.y >= ground && end < ground;
        d.rayResult(hit, ray.from + ray.delta * (hit ? (ground - ray.from.y) / ray.delta.y : 1.0f));
    }
}
static float tilt(const Drone& d) { return std::acos(std::clamp(d.pose().up.y, -1.0f, 1.0f)) * 57.2958f; }

static Drone hovering(Model model, FlightMode mode = FlightMode::Angle) {
    Drone d;
    d.choose(model);
    d.spawn(DronePose::lookingAt({}, { 0, 0, -1 }));
    d.mode = mode;
    return d;
}

// The fastest it goes without losing height, whatever the tilt
static float topSpeed(Model model) {
    if (airframeOf(model).assisted) {
        Drone d = hovering(model);
        for (int i = 0; i < 900; ++i) step(d, { 0, 0, 1, 0 });
        return std::fabs(d.velocity().y) < 1 ? -d.velocity().z : 0;
    }
    float best = 0;
    for (float angle = 30; angle < 88; angle += 1) {
        Drone d = hovering(model, FlightMode::Acro);
        while (tilt(d) < angle) step(d, { 0, 0, 0.3f, 0 }, 1 / 240.0f);
        for (int i = 0; i < 900; ++i) step(d, { 1, 0, 0, 0 });
        if (d.velocity().y > -0.5f) best = std::max(best, -d.velocity().z);
    }
    return best;
}

static void testAirframes() {
    bool hovers = true, fast = true, solid = true, wind = true;
    for (int i = 0; i < static_cast<int>(Model::Count); ++i) {
        const Model model = static_cast<Model>(i);
        const Airframe& frame = airframeOf(model);
        Drone d = hovering(model);
        for (int k = 0; k < 600; ++k) step(d, {});
        const float drift = length(d.pose().pos);
        const float top = topSpeed(model);
        d = hovering(model);
        float climb = 0, fall = 0;
        for (int k = 0; k < 300; ++k) { step(d, { 1, 0, 0, 0 }); climb = std::max(climb, d.velocity().y); }
        d = hovering(model);
        for (int k = 0; k < 600; ++k) { step(d, { -1, 0, 0, 0 }); fall = std::max(fall, -d.velocity().y); }
        d = hovering(model);
        d.air.wind = { 10, 0, 0 };
        for (int k = 0; k < 60; ++k) step(d, {});
        const float carried = d.velocity().x;
        for (int k = 0; k < 600; ++k) step(d, {});
        wind = wind && (frame.assisted ? std::fabs(d.velocity().x) < 1.5f : d.velocity().x > 5);
        // Dropped on the ground from different heights, full throttle down
        float lowest = 1e9f;
        for (bool realistic : { false, true }) {
            for (float dt : { 1 / 30.0f, 1 / 60.0f }) {
                d = hovering(model);
                d.realistic = realistic;
                for (int k = 0; k < 300; ++k) { step(d, { -1, 0, k % 60 < 30 ? 1.0f : 0.0f, 0 }, dt, -8); lowest = std::min(lowest, d.pose().pos.y + 8); }
            }
        }
        std::printf("%-17ls drift %.2f m, top %.0f km/h (real: %.0f), climb %.0f, fall %.0f, 1 s in a 36 km/h wind: %.0f km/h, lowest %.3f m\n",
            frame.name, drift, top * 3.6f, frame.topSpeed * 3.6f, climb * 3.6f, fall * 3.6f, carried * 3.6f, lowest);
        hovers = hovers && drift < 0.5f;
        fast = fast && std::fabs(top / frame.topSpeed - 1) < 0.1f;
        solid = solid && lowest > frame.radius * 0.35f;
        if (frame.assisted) fast = fast && std::fabs(climb - frame.climb) < 1 && std::fabs(fall - frame.descent) < 1;
    }
    check(hovers, "every drone hovers with centred sticks");
    check(fast, "every drone reaches the top speed of a real one, within 10 %");
    check(solid, "none goes through the ground");
    check(wind, "the wind carries them away, except the one that holds its place");

    Drone camera = hovering(Model::CameraDrone, FlightMode::Acro);
    float worst = 0;
    for (int i = 0; i < 180; ++i) { step(camera, { 0, 0, 1, 1 }); worst = std::max(worst, tilt(camera)); }
    for (int i = 0; i < 240; ++i) step(camera, {});
    std::printf("camera drone: leans up to %.0f deg, %.2f m/s once released\n", worst, length(camera.velocity()));
    check(worst < 40 && length(camera.velocity()) < 0.3f, "the camera drone never flips and stops by itself");
}

static void testBlast() {
    const float close = length(blastOf({}, { 1, 0, 0 })), away = length(blastOf({}, { 8, 0, 0 }));
    check(close > 20 && away > 3 && away < close * 0.5f && length(blastOf({}, { 13, 0, 0 })) == 0, "an explosion pushes less from afar");
    check(blastOf({}, { 0, 0, -3 }).z < 0 && isFinite(blastOf({}, {})), "away from its centre");
    Drone light = hovering(Model::TinyWhoop), heavy = hovering(Model::LongRange);
    for (Drone* d : { &light, &heavy }) { d->realistic = true; d->strike({ 10, 0, 0 }, {}); }
    check(light.velocity().x > heavy.velocity().x * 1.3f && light.control() < 0.1f, "a light drone is thrown further");
}

static int widthOf(const Placed& p) { return p.deep ? p.panel.width / 2 : p.panel.width; } // the rest is distances
static void blend(Panel& onto, const Placed& p) {
    for (int y = 0; y < p.panel.height; ++y) {
        for (int x = 0; x < widthOf(p); ++x) {
            const uint32_t s = p.panel.pixels[static_cast<size_t>(y) * p.panel.width + x], a = s >> 24;
            uint32_t& d = onto.pixels[static_cast<size_t>(y + p.y) * onto.width + x + p.x];
            uint32_t out = 0xFF000000;
            for (int c = 0; c < 24; c += 8) out |= ((s >> c & 255) * a + (d >> c & 255) * (255 - a)) / 255 << c;
            d = out;
        }
    }
}

static void testView(const char* directory) {
    bool seen = true;
    double slowest = 0;
    Panel sheet;
    constexpr int kWidth = 640, kHeight = 420;
    sheet.width = kWidth * 3;
    sheet.height = kHeight * 5;
    sheet.pixels.assign(static_cast<size_t>(sheet.width) * sheet.height, 0);
    for (int i = 0; i < static_cast<int>(Model::Count) * 2; ++i) {
        DroneView view;
        view.model = static_cast<Model>(i % static_cast<int>(Model::Count));
        const Mesh& mesh = meshOf(view.model);
        const bool front = i >= static_cast<int>(Model::Count);
        view.ground = mesh.reach * 0.9f;
        view.turned = 0.4f;
        const float back = mesh.reach * 2.6f;
        view.camera = DronePose::lookingAt(front ? Vec3{ back * 0.6f, back * 0.35f, -back * 0.75f } : Vec3{ -back * 0.25f, back * 0.5f, back * 0.85f }, {});
        Panel cell;
        cell.width = kWidth;
        cell.height = kHeight;
        cell.pixels.assign(static_cast<size_t>(kWidth) * kHeight, 0);
        for (int y = 0; y < kHeight; ++y) for (int x = 0; x < kWidth; ++x) cell.pixels[static_cast<size_t>(y) * kWidth + x] = 0xFF000000 | (120 + y / 8) << 16 | (160 + y / 10) << 8 | (130 - y / 8);
        blend(cell, drawDroneShadow(view, kWidth, kHeight));
        const Placed drone = drawDrone(view, kWidth, kHeight);
        seen = seen && widthOf(drone) > kWidth / 5 && drone.panel.height > kHeight / 6;
        blend(cell, drone);
        for (int y = 0; y < kHeight; ++y) std::copy_n(&cell.pixels[static_cast<size_t>(y) * kWidth], kWidth, &sheet.pixels[static_cast<size_t>(y + i / 3 * kHeight) * sheet.width + i % 3 * kWidth]);
        const auto start = std::chrono::steady_clock::now();
        for (int k = 0; k < 10; ++k) drawDrone(view, 1920, 1080);
        const double took = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count() / 10;
        slowest = std::max(slowest, took);
        if (!front) std::printf("%-17ls %zu triangles, %.0f mm from the centre to the tips, %.1f ms\n", airframeOf(view.model).name, mesh.triangles.size(), mesh.reach * 1000, took);
    }
    std::printf("3D drone filling a 1080p screen: up to %.2f ms\n", slowest);
    check(seen, "every model is drawn");
    if (directory) saveBmp(sheet, (std::string(directory) + "\\models.bmp").c_str());

    // Strange places must not crash it: behind, inside, on the edge, far away.
    DroneView view;
    bool sane = true;
    for (Vec3 at : { Vec3{ 0, 0, 5 }, Vec3{ 0, 0, 0 }, Vec3{ 0.02f, 0, -0.03f }, Vec3{ 3, 0, -3.2f }, Vec3{ 0, 2, -3 }, Vec3{ 0, 0, -5000 } }) {
        view.drone.pos = at;
        view.ground = 0.2f;
        const Placed p = drawDrone(view, 1920, 1080), s = drawDroneShadow(view, 1920, 1080);
        for (const Placed* q : { &p, &s }) sane = sane && q->x >= 0 && q->y >= 0 && q->x + widthOf(*q) <= 1920 && q->y + q->panel.height <= 1080;
    }
    check(sane, "never drawn outside of the screen");
}

int testModels() {
    testAirframes();
    testBlast();
    char* directory = nullptr;
    size_t size = 0;
    _dupenv_s(&directory, &size, "FPV_TEST_PICTURES");
    testView(directory);
    std::free(directory);
    return s_failures;
}
