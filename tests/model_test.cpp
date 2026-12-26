// Every drone to choose from: does it fly like the real one, and does it look right?
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <string>
#include <vector>

#include "drone_model.h"
#include "gear_shape.h"
#include "drone_view.h"
#include "pilot_pose.h"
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
    check(madaMesh().triangles.size() == 12000 && madaMesh().reach > 0.1f && madaMesh().reach < 0.17f, "the other one is there too");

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

    DroneView menu; // in the inventory, on the right of the picture
    menu.drone.pos = { 0, 0, -5 };
    const Placed middle = drawDrone(menu, 1280, 720);
    menu.aside = 0.295f;
    const Placed right = drawDrone(menu, 1280, 720);
    check(std::abs(right.x - middle.x - 378) <= 2 && right.y == middle.y, "a camera that looks aside moves the drone in the picture");
}

// A simple person of Link's size, arms down. X = to the left, Z = ahead.
static std::vector<BoneFrame> person(std::vector<std::string>& names, std::vector<int>& parents) {
    std::vector<BoneFrame> out;
    const auto add = [&](const std::string& name, const std::string& parent, BoneFrame frame) {
        const auto it = std::find(names.begin(), names.end(), parent);
        parents.push_back(it == names.end() ? -1 : static_cast<int>(it - names.begin()));
        names.push_back(name);
        out.push_back(frame);
    };
    const auto upright = [](Vec3 pos) { return BoneFrame{ { 0, 1, 0 }, { 0, 0, 1 }, { 1, 0, 0 }, pos }; };
    add("Root", "", { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 }, {} });
    add("Spine_2", "Root", upright({ 0, 1.11f, 0.08f }));
    for (float s : { 1.0f, -1.0f }) {
        const std::string end = s > 0 ? "_L" : "_R";
        const auto limb = [&](Vec3 pos) { return BoneFrame{ { 0, -s, 0 }, { 0, 0, s }, { -1, 0, 0 }, pos }; };
        add("Arm_1" + end, "Spine_2", limb({ s * 0.18f, 1.32f, 0.04f }));
        add("Arm_2" + end, "Arm_1" + end, limb({ s * 0.18f, 1.08f, 0.04f }));
        add("Wrist_Assist" + end, "Arm_2" + end, limb({ s * 0.18f, 0.823f, 0.04f }));
        add("Wrist" + end, "Arm_2" + end, limb({ s * 0.18f, 0.803f, 0.04f }));
        for (int f = 0; f < 5; ++f) {
            const std::string finger = std::string("Finger_") + static_cast<char>('A' + f) + "_";
            for (int i = 0; i < 3; ++i) {
                const Vec3 pos = f == 0 ? Vec3{ s * (0.163f - (i > 0) * 0.012f - (i > 1) * 0.006f), 0.778f - (i > 0) * 0.049f - (i > 1) * 0.026f, 0.066f + (i > 0) * 0.021f + (i > 1) * 0.011f }
                    : Vec3{ s * 0.18f, 0.701f - (i > 0) * 0.045f - (i > 1) * 0.028f, 0.068f - (f - 1) * 0.025f };
                add(finger + std::to_string(i + 1) + end, i ? finger + std::to_string(i) + end : "Wrist" + end, limb(pos));
            }
        }
    }
    add("Head", "Spine_2", upright({ 0, 1.50f, 0.04f }));
    return out;
}

static void testPilot(const char* directory) {
    std::vector<std::string> names;
    std::vector<int> parents;
    const std::vector<BoneFrame> still = person(names, parents);
    PilotPose pose;
    check(!pose.learn({ "Root" }, { -1 }) && pose.bones() == 0 && pose.learn(names, parents), "the bones of the pilot are found by name");
    const auto at = [&](const char* name) { return std::find(names.begin(), names.end(), name) - names.begin(); };
    bool whole = true, holds = true, thumbs = true;
    for (const Sticks& sticks : { Sticks{}, Sticks{ 1, 1, 1, 1 }, Sticks{ -1, -1, -1, -1 }, Sticks{ -1, 1, 1, -1 } }) {
        std::vector<BoneFrame> bones = still;
        pose.hold(bones, sticks, 1);
        for (size_t i = 0; i < bones.size(); ++i) {
            const BoneFrame& b = bones[i];
            whole = whole && isFinite(b.pos) && std::fabs(length(b.x) - 1) < 0.01f && length(cross(b.x, b.y) - b.z) < 0.02f;
            if (parents[i] >= 0) whole = whole && std::fabs(length(b.pos - bones[parents[i]].pos) - length(still[i].pos - still[parents[i]].pos)) < 0.002f;
        }
        const DronePose radio = pose.radio(bones);
        for (bool left : { true, false }) {
            const Vec3 away = bones[at(left ? "Wrist_L" : "Wrist_R")].pos - radio.pos;
            holds = holds && length(away) < 0.16f && dot(away, radio.right()) * (left ? -1 : 1) > 0.08f;
            const BoneFrame& nail = bones[at(left ? "Finger_A_3_L" : "Finger_A_3_R")];
            const Vec3 tip = stickTip(left, sticks), end = nail.pos + nail.x * (left ? 0.024f : -0.024f);
            const float miss = length(end - (radio.pos + radio.right() * tip.x + radio.up * tip.y - radio.fwd * tip.z));
            if (miss > 0.012f) std::printf("thumb %.0f mm away\n", miss * 1000);
            thumbs = thumbs && miss < 0.012f;
        }
    }
    check(whole, "his bones keep their length");
    check(holds, "a hand on each side of the radio");
    check(thumbs, "his thumbs follow the sticks");
    std::vector<BoneFrame> half = still;
    pose.hold(half, {}, 0);
    check(length(half[at("Wrist_L")].pos - still[at("Wrist_L")].pos) < 1e-6f, "and nothing moves out of flight");

    // The same, ready for the game
    const GearShape& gear = gearShape();
    bool complete = gear.vertices() > 1000 && gear.vertices() < 0x10000 && gear.corners() % 3 == 0 && gear.texture.size() == static_cast<size_t>(GearShape::kTextureSize) * GearShape::kTextureSize * 4;
    for (int i = 0; i < 4; ++i) complete = complete && gear.buffers[i].size() == static_cast<size_t>(gear.vertices()) * GearShape::kStrides[i];
    for (size_t i = 0; i < gear.indices.size(); i += 2) complete = complete && static_cast<uint32_t>(gear.indices[i] << 8 | gear.indices[i + 1]) < gear.vertices();
    for (uint8_t bone : gear.buffers[1]) complete = complete && bone < GearShape::Bones;
    for (size_t i = 0; i < gear.buffers[0].size(); i += 8) complete = complete && gear.buffers[0][i + 6] == 0x3C && gear.buffers[0][i + 7] == 0 && (gear.buffers[0][i] & 0x7F) < 0x37; // 1, and less than 0.44 m
    size_t bytes = gear.indices.size() + gear.texture.size() * 2, each[GearShape::Bones] = {};
    for (const auto& buffer : gear.buffers) bytes += buffer.size();
    for (uint8_t bone : gear.buffers[1]) ++each[bone];
    std::printf("gear and shadows for the game: %u vertices (", gear.vertices());
    for (size_t count : each) std::printf(" %zu", count);
    std::printf(" ), %u triangles, %zu KB\n", gear.corners() / 3, bytes / 1024);
    check(bytes < 940 * 1024, "the gear and the shadows fit where they go");
    check(complete, "the gear is in the form the game takes");

    std::vector<BoneFrame> bones = still;
    const Sticks sticks{ 0.3f, -0.4f, 0.8f, 0.2f };
    pose.hold(bones, sticks, 1);
    PilotView pilot;
    pilot.goggles = pose.goggles(bones);
    pilot.radio = pose.radio(bones);
    pilot.sticks = sticks;
    Panel sheet;
    constexpr int kWidth = 800, kHeight = 700;
    sheet.width = kWidth * 2;
    sheet.height = kHeight * 2;
    sheet.pixels.assign(static_cast<size_t>(sheet.width) * sheet.height, 0xFF6E8C96);
    const struct { Vec3 from, to; } eyes[4] = { { { 0.5f, 1.7f, 1.0f }, { 0, 1.35f, 0.1f } }, { pilot.radio.pos + pilot.radio.up * 0.33f - pilot.radio.fwd * 0.1f, pilot.radio.pos },
        { pilot.radio.pos - pilot.radio.up * 0.4f + pilot.radio.fwd * 0.1f, pilot.radio.pos }, { { -0.45f, 1.75f, -0.45f }, { 0, 1.4f, 0.15f } } };
    bool seen = true;
    for (int i = 0; i < 4; ++i) {
        DroneView view;
        view.camera = DronePose::lookingAt(eyes[i].from, eyes[i].to);
        Placed gear = drawPilot(view, pilot, kWidth, kHeight);
        seen = seen && widthOf(gear) > 100;
        // The bones, as lines of dots
        Panel cell;
        cell.width = kWidth;
        cell.height = kHeight;
        cell.pixels.assign(static_cast<size_t>(kWidth) * kHeight, 0xFF6E8C96);
        const auto dots = [&] {
            const float scale = kHeight * 0.5f / std::tan(view.fieldOfView * 0.5f);
            for (size_t b = 0; b < bones.size(); ++b) {
                if (parents[b] < 0) continue;
                for (int k = 0; k <= 60; ++k) {
                    const Vec3 p = bones[parents[b]].pos + (bones[b].pos - bones[parents[b]].pos) * (k / 60.0f) - view.camera.pos;
                    const float z = dot(p, view.camera.fwd);
                    if (z < 0.05f) continue;
                    const int x = static_cast<int>(kWidth / 2 + dot(p, view.camera.right()) / z * scale), y = static_cast<int>(kHeight / 2 - dot(p, view.camera.up) / z * scale);
                    for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
                        if (x + dx >= 0 && y + dy >= 0 && x + dx < kWidth && y + dy < kHeight) cell.pixels[static_cast<size_t>(y + dy) * kWidth + x + dx] = 0xFFFF40C0;
                    }
                }
            }
        };
        blend(cell, gear);
        dots();
        for (int y = 0; y < kHeight; ++y) std::copy_n(&cell.pixels[static_cast<size_t>(y) * kWidth], kWidth, &sheet.pixels[static_cast<size_t>(y + i / 2 * kHeight) * sheet.width + i % 2 * kWidth]);
    }
    check(seen, "his goggles and his radio are drawn");
    DroneView close;
    close.camera = DronePose::lookingAt(eyes[0].from, eyes[0].to);
    const auto start = std::chrono::steady_clock::now();
    for (int k = 0; k < 20; ++k) drawPilot(close, pilot, 1920, 1080);
    std::printf("gear of the pilot, 1 m away in 1080p: %.1f ms\n", std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count() / 20);
    if (directory) saveBmp(sheet, (std::string(directory) + "\\pilot.bmp").c_str());
}

static void testBeam(const char* directory) {
    Panel sheet;
    constexpr int kWidth = 800, kHeight = 700;
    sheet.width = kWidth * 5;
    sheet.height = kHeight;
    sheet.pixels.assign(static_cast<size_t>(sheet.width) * sheet.height, 0xFF4A6048);
    // From behind, from inside, from below. Then bent to a chest, from the side and from behind.
    const Vec3 eyes[5][2] = { { { 0, 9, 9 }, { 0, 6, 0 } }, { { 0, 8, 0 }, { 0.01f, 0, -1 } }, { { 0, 1.7f, 8 }, { 0, 5, 0 } }, { { 5, 7.5f, -1.5f }, { 0, 6.8f, -1.5f } }, { { 0, 9, 3 }, { 0, 7, -2 } } };
    bool seen = true;
    for (int i = 0; i < 5; ++i) {
        DroneView view;
        view.camera = DronePose::lookingAt(eyes[i][0], eyes[i][1]);
        view.drone.pos = { 0, 8, 0 };
        view.size = 1.4f;
        BeamView beam;
        beam.from = view.drone.pos;
        beam.to = i < 3 ? Vec3{ 0, 0, 0 } : Vec3{ 0, 6, -3.5f };
        beam.leave = { 0, i < 3 ? -2.5f : -2.2f, 0 };
        beam.arrive = i < 3 ? Vec3{ 0, 2.5f, 0 } : Vec3{ 0, 0.9f, 1.2f };
        if (i >= 3) {
            beam.top = 0.16f;
            beam.end = 0.5f;
            beam.waist = 0.35f;
            beam.sway = 0.05f;
            beam.glow = 1;
        }
        beam.grip = i == 2 ? 1.0f : 0.0f;
        beam.time = 0.4f;
        const Placed light = drawBeam(view, beam, kWidth, kHeight);
        seen = seen && widthOf(light) > 40 && light.deep;
        Panel cell;
        cell.width = kWidth;
        cell.height = kHeight;
        cell.pixels.assign(static_cast<size_t>(kWidth) * kHeight, 0xFF4A6048);
        if (i != 1) blend(cell, drawDrone(view, kWidth, kHeight));
        blend(cell, light);
        for (int y = 0; y < kHeight; ++y) std::copy_n(&cell.pixels[static_cast<size_t>(y) * kWidth], kWidth, &sheet.pixels[static_cast<size_t>(y) * sheet.width + i * kWidth]);
    }
    check(seen, "the magnetic beam is seen from everywhere");
    DroneView away;
    away.camera = DronePose::lookingAt({ 0, 9, 9 }, { 0, 9, 30 });
    BeamView beam;
    beam.from = { 0, 8, 0 };
    beam.leave = { 0, -2.5f, 0 };
    beam.arrive = { 0, 2.5f, 0 };
    check(drawBeam(away, beam, kWidth, kHeight).panel.pixels.empty(), "not behind the camera");
    away.camera = DronePose::lookingAt({ 0, 8, 0 }, { 0.01f, 0, -1 });
    const auto start = std::chrono::steady_clock::now();
    for (int k = 0; k < 20; ++k) drawBeam(away, beam, 1920, 1080);
    std::printf("magnetic beam from inside, 1080p: %.1f ms\n", std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count() / 20);
    if (directory) saveBmp(sheet, (std::string(directory) + "\\beam.bmp").c_str());
}

int testModels() {
    testAirframes();
    testBlast();
    char* directory = nullptr;
    size_t size = 0;
    _dupenv_s(&directory, &size, "FPV_TEST_PICTURES");
    testView(directory);
    testPilot(directory);
    testBeam(directory);
    std::free(directory);
    return s_failures;
}
