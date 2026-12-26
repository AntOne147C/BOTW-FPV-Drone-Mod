// Weather, stick calibration, settings and menu.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string>

#include "chase_camera.h"
#include "gesture.h"
#include "platter.h"
#include "push.h"
#include "secret.h"
#include "hud.h"
#include "laser_shot.h"
#include "camera_tilt.h"
#include "blackout.h"
#include "button_guard.h"
#include "orbit.h"
#include "lightning.h"
#include "lock_on.h"
#include "magnet.h"
#include "key_map.h"
#include "menu.h"
#include "arm.h"
#include "runes.h"
#include "panel.h"
#include "updraft.h"
#include "weather.h"

static int s_failures = 0;
static void check(bool ok, const char* what) {
    std::printf("%s %s\n", ok ? "ok  " : "FAIL", what);
    if (!ok) ++s_failures;
}

struct Flight {
    Drone drone;
    Vec3 meanWind;
    float gust = 0;      // largest difference with the mean wind
    float worstTilt = 0; // degrees
};

// Hands off the sticks for a while, above a flat ground at `altitude` metres below, maybe under a roof
// or behind a wall that is upwind.
static Flight hover(Conditions c, float altitude, float seconds, float dt, bool wall = false, bool roof = false) {
    Flight f;
    Airflow airflow;
    f.drone.spawn(DronePose::lookingAt({}, { 0, 0, -1 }));
    std::vector<Vec3> winds;
    for (float t = 0; t < seconds; t += dt) {
        const Vec3 pos = f.drone.pose().pos;
        airflow.beginStep(pos, c, dt);
        f.drone.air = airflow.air();
        f.drone.beginStep({}, dt);
        Ray ray;
        while (f.drone.nextRay(ray)) f.drone.rayResult(false, {});
        while (airflow.nextRay(ray)) {
            const Vec3 d = ray.delta;
            if (d.y < 0) airflow.rayResult(altitude < -d.y, pos + Vec3{ 0, -altitude, 0 });
            else if (d.y > 0) airflow.rayResult(roof, pos + Vec3{ 0, 3, 0 });
            else airflow.rayResult(wall, pos + normalize(d) * 2);
        }
        if (t > 10) winds.push_back(f.drone.air.wind);
        f.worstTilt = std::max(f.worstTilt, std::acos(std::clamp(f.drone.pose().up.y, -1.0f, 1.0f)) * 57.2958f);
    }
    for (Vec3 w : winds) f.meanWind = f.meanWind + w * (1.0f / winds.size());
    for (Vec3 w : winds) f.gust = std::max(f.gust, length(w - f.meanWind));
    return f;
}

// Fires and Revali's Gale lift every drone, with the sticks released, even without the weather effect.
static void testUpdraft() {
    const Updraft fire{ { 0, 0, 0 }, { 0, 1, 0 }, 4, 10, 10 };
    check(fire.at({ 0, 5, 0 }).y > 9.9f && length(fire.at({ 6, 5, 0 })) == 0 && length(fire.at({ 0, 13, 0 })) == 0 && length(fire.at({ 0, -3, 0 })) == 0, "air rises above a fire, not around it");
    check(length(Updraft{}.at({})) == 0 && strongest({ 0, 3, 0 }, { 0, 7, 0 }).y == 7, "the strongest one counts");
    const auto fly = [&](Model model, Vec3 from) {
        Drone d;
        d.choose(model);
        d.spawn(DronePose::lookingAt(from, { 0, 0, -1 }));
        Airflow airflow;
        Conditions c;
        c.strength = 0;
        float highest = 0;
        for (int i = 0; i < 300; ++i) {
            c.updraft = fire.at(d.pose().pos);
            airflow.beginStep(d.pose().pos, c, 1 / 60.0f);
            d.air = airflow.air();
            d.beginStep({}, 1 / 60.0f);
            Ray ray;
            while (d.nextRay(ray)) d.rayResult(false, {});
            while (airflow.nextRay(ray)) airflow.rayResult(false, {});
            highest = std::max(highest, d.pose().pos.y - from.y);
        }
        return highest;
    };
    bool lifted = true, calm = true;
    for (Model model : { Model::TinyWhoop, Model::Freestyle, Model::CameraDrone, Model::Sheikah }) {
        const float inside = fly(model, { 0, 2, 0 }), outside = fly(model, { 9, 2, 0 });
        std::printf("Above a fire, drone %d rises %.1f m, beside it %.1f m\n", static_cast<int>(model), inside, outside);
        lifted &= inside > 2;
        calm &= outside < 0.5f;
    }
    check(lifted, "a fire lifts every drone");
    check(calm, "not when it is beside it");
}

static void testWeather() {
    Conditions c;
    c.windSpeed = 5;
    const char* names[] = { "blue sky", "cloudy", "rain", "heavy rain", "snow", "heavy snow", "storm", "storm+rain", "sun+rain" };
    float gusts[9] = {}, means[9] = {};
    bool sane = true;
    for (int i = 0; i < 9; ++i) {
        c.weather = static_cast<Weather>(i);
        const Flight f = hover(c, 10, 60, 1 / 60.0f);
        const Vec3 v = f.drone.velocity();
        std::printf("%-11s wind %.0f km/h, gusts +%.0f km/h, hands off: drifts at %.0f km/h, tilt up to %.0f deg, sinks %.1f m/s\n",
            names[i], length(f.meanWind) * 3.6f, f.gust * 3.6f, std::hypot(v.x, v.z) * 3.6f, f.worstTilt, -v.y);
        gusts[i] = f.gust;
        means[i] = length(f.meanWind);
        sane = sane && isFinite(v) && length(v) < 25 && f.worstTilt < 35 && f.meanWind.x > 0 && v.x > 0;
    }
    check(sane, "every weather pushes the drone downwind and stays flyable");
    check(means[0] > 4 && means[0] < 6 && gusts[0] < 4, "blue sky: the game's own wind, few gusts");
    check(means[7] > means[3] && means[3] > means[2] && gusts[7] > gusts[0] * 3, "worse weather is windier and rougher");

    c.weather = Weather::HeavyRain;
    const float dry = hover({}, 10, 30, 1 / 60.0f).drone.pose().pos.y;
    c.windSpeed = 0;
    const Flight wet = hover(c, 10, 30, 1 / 60.0f);
    check(wet.drone.air.rain > 0.95f && std::fabs(dry) < 0.5f, "rain reaches the drone");
    check(hover(c, 10, 30, 1 / 60.0f, false, true).drone.air.rain < 0.05f, "no rain under a roof");
    c.windSpeed = 8;
    const float open = length(hover(c, 10, 60, 1 / 60.0f).meanWind);
    check(length(hover(c, 10, 60, 1 / 60.0f, true).meanWind) < open * 0.4f, "a wall shelters from the wind");
    check(length(hover(c, 1, 60, 1 / 60.0f).meanWind) < open * 0.6f, "less wind near the ground");
    const Flight house = hover(c, 2, 60, 1 / 60.0f, true, true);
    check(length(house.meanWind) < 0.01f && house.gust < 0.05f, "no wind in a house");
    check(length(hover(c, 10, 60, 1 / 60.0f, false, true).meanWind) > open * 0.7f, "a roof without walls doesn't stop it");
    const float fast = length(hover(c, 10, 60, 1 / 120.0f).meanWind), slow = length(hover(c, 10, 60, 1 / 30.0f).meanWind);
    check(std::fabs(fast - slow) < open * 0.2f, "same wind whatever the frame rate");

    c.outdoors = false;
    check(length(hover(c, 10, 20, 1 / 60.0f).drone.pose().pos) < 0.5f, "no weather in a shrine");
    c.outdoors = true;
    c.strength = 0;
    check(length(hover(c, 10, 20, 1 / 60.0f).drone.pose().pos) < 0.5f, "no weather when switched off");
    c.strength = 2;
    check(length(hover(c, 10, 60, 1 / 60.0f).meanWind) > open * 1.6f, "200 % really is stronger");

    // Leaning into the wind must be enough to hold a position in a storm.
    c = {};
    c.weather = Weather::StormRain;
    Drone drone;
    Airflow airflow;
    drone.spawn(DronePose::lookingAt({}, { 0, 0, -1 }));
    float farthest = 0;
    Vec3 lean; // a pilot soon learns how much the wind asks for
    for (int i = 0; i < 60 * 60; ++i) {
        airflow.beginStep(drone.pose().pos, c, 1 / 60.0f);
        airflow.rayResult(false, {});
        drone.air = airflow.air();
        const Vec3 p = drone.pose().pos, v = drone.velocity();
        Sticks in;
        lean = lean + p * (0.03f / 60);
        in.roll = std::clamp(-0.08f * p.x - 0.12f * v.x - lean.x, -1.0f, 1.0f);
        in.pitch = std::clamp(0.08f * p.z + 0.12f * v.z + lean.z, -1.0f, 1.0f);
        in.throttle = std::clamp(-0.2f * p.y - 0.2f * v.y, -1.0f, 1.0f);
        drone.beginStep(in, 1 / 60.0f);
        Ray ray;
        while (drone.nextRay(ray)) drone.rayResult(false, {});
        farthest = std::max(farthest, length(drone.pose().pos));
    }
    std::printf("storm, pilot holding: strays up to %.1f m\n", farthest);
    check(farthest < 15, "a pilot can hold the drone in a storm");
}

// Moves to a line of the menu by its name. False if it isn't on this page.
static bool select(Menu& menu, const wchar_t* label) {
    for (int i = 0; i < 30; ++i) {
        for (const Menu::Line& line : menu.lines()) {
            if (line.style == Menu::Style::Selected && line.label == label) return true;
        }
        menu.key(Menu::Key::Down);
    }
    return false;
}

static void testCalibration() {
    // Travel measured on the player's pad: up 0.81, forward 0.50, right 0.44...
    const auto pad = [](Sticks s) {
        return Sticks{ s.throttle * (s.throttle > 0 ? 0.81f : 1.0f), s.yaw * (s.yaw > 0 ? 0.45f : 0.85f),
            s.pitch * (s.pitch > 0 ? 0.50f : 0.99f), s.roll * (s.roll > 0 ? 0.44f : 0.92f) };
    };
    Settings settings;
    Menu menu(settings);
    menu.key(Menu::Key::Toggle);
    select(menu, L"More settings");
    menu.key(Menu::Key::Accept);
    check(!select(menu, L"Forget the calibration"), "nothing to forget before the first calibration");
    select(menu, L"Calibrate the sticks");
    menu.key(Menu::Key::Accept);
    check(menu.calibrating(), "the calibration starts from the menu");
    menu.key(Menu::Key::Accept);
    check(menu.calibrating(), "it can't be saved before the sticks were moved");
    for (int i = 0; i < 200; ++i) {
        const float a = i * 0.05f;
        menu.sample(pad({ std::sin(a), std::cos(a), std::sin(a), std::cos(a) }));
    }
    menu.key(Menu::Key::Accept);
    check(!menu.calibrating() && menu.takeChanged() && !menu.takeChanged(), "and is saved once");
    bool full = true;
    for (float v : { 1.0f, -1.0f }) {
        const Sticks s = settings.sticks.apply(pad({ v, v, v, v }));
        full = full && s.throttle == v && s.yaw == v && s.pitch == v && s.roll == v;
    }
    check(full, "full travel in every direction afterwards");
    const Sticks half = settings.sticks.apply(pad({ 0.5f, 0.5f, 0.5f, -0.5f }));
    check(std::fabs(half.pitch - 0.51f) < 0.02f && std::fabs(half.roll + 0.51f) < 0.02f && settings.sticks.apply({}).pitch == 0, "half stick is half, centre is centre");

    const float travel = settings.sticks.travel(4);
    menu.key(Menu::Key::Accept);
    menu.sample({ 1, 1, 1, 1 });
    menu.key(Menu::Key::Back);
    check(menu.open() && !menu.calibrating() && settings.sticks.travel(4) == travel, "cancelling keeps the old calibration");
    check(select(menu, L"Forget the calibration"), "it can be forgotten");
    const StickCalibration kept = settings.sticks;
    menu.key(Menu::Key::Accept);
    check(!settings.sticks.calibrated() && select(menu, L"Calibrate the sticks") && !select(menu, L"Forget the calibration"), "the line goes away once done");
    settings.sticks = kept;

    // Saved and read back, damaged files included.
    settings.weather = 3;
    settings.acro = true;
    settings.enemies = Enemies::Attack;
    settings.flightSpeed = 150;
    settings.display = false;
    settings.realistic = true;
    settings.ramming = false;
    settings.model = Model::Racer;
    settings.chase = true;
    const wchar_t* path = L"options_test.ini";
    Settings read;
    check(settings.save(path) && read.load(path) && read.weather == 3 && read.acro && read.enemies == Enemies::Attack && read.flightSpeed == 150 && !read.display && read.realistic && !read.ramming && read.model == Model::Racer && read.chase && std::fabs(read.sticks.travel(4) - travel) < 0.002f, "settings survive a restart");
    std::FILE* file = nullptr;
    if (_wfopen_s(&file, path, L"w") == 0) {
        std::fputs("weather=99\ndrone=42\nenemies=7\nflightSpeed=100000\nmaxTilt=abc\nstick4=0\nstick9=1\nmaxRate=nan\nnonsense\n=\ncameraTilt=-1e30\nsounds=-50\n", file);
        std::fclose(file);
    }
    Settings bad;
    bad.load(path);
    check(bad.weather == 8 && bad.model == Model::Sheikah && bad.enemies == Enemies::Attack && bad.flightSpeed == 100 && bad.maxTilt == 55 && bad.maxRate == 550 && bad.cameraTilt == 20 && bad.sounds == 0 && bad.sticks.travel(4) > 0.2f, "a damaged file does no harm");
    if (_wfopen_s(&file, path, L"w") == 0) { // as v0.3.0 saved it
        constexpr int kPads[] = { 12, 4, 3, 5, 13, 9, 0, 14, 15, 2, 1, 6, 7 }, kKeys[] = { 118, 'M', 'R', 'V', '1', '2', 33, 34, 120, 32, 'T', 'F', 'X' };
        for (int i = 0; i < 13; ++i) std::fprintf(file, "padAction%d=%d\n", i, kPads[i]);
        for (int i = 0; i < 13; ++i) std::fprintf(file, "keyAction%d=%d\n", i, kKeys[i]);
        std::fclose(file);
    }
    Settings old;
    old.load(path);
    const Controls usual;
    check(std::equal(usual.pad, usual.pad + Controls::kActions, old.controls.pad) && old.controls.key[RadioMap::Lock] == 'X' && old.controls.key[RadioMap::Magnet] == 'G' && old.controls.key[RadioMap::Map] == 'N', "the buttons of v0.3.0 stay where they were");
    old.controls.setPad(RadioMap::Map, 0x20000);
    Settings again;
    check(old.save(path) && again.load(path) && again.controls == old.controls, "and those of this version too");
    _wremove(path);
}

// Writes a BMP so that the menu can be looked at without the game.
void saveBmp(const Panel& panel, const char* path) {
    std::FILE* file = nullptr;
    if (fopen_s(&file, path, "wb") != 0) return;
    const uint32_t size = static_cast<uint32_t>(panel.pixels.size() * 4);
    const auto u16 = [&](uint16_t v) { std::fwrite(&v, 2, 1, file); };
    const auto u32 = [&](uint32_t v) { std::fwrite(&v, 4, 1, file); };
    u16(0x4D42); u32(54 + size); u32(0); u32(54);
    u32(40); u32(panel.width); u32(static_cast<uint32_t>(-panel.height)); u16(1); u16(32);
    u32(0); u32(size); u32(0); u32(0); u32(0); u32(0);
    std::fwrite(panel.pixels.data(), 4, panel.pixels.size(), file);
    std::fclose(file);
}

static void testMenu(const char* directory) {
    Settings settings;
    Menu menu(settings);
    menu.status = L"Game wind: 17 km/h     At the drone: 12 km/h";
    menu.key(Menu::Key::Right);
    check(settings.weather == -1, "a closed menu ignores keys");
    menu.key(Menu::Key::Toggle);
    menu.key(Menu::Key::Left);
    check(settings.model == Model::Cinewhoop, "the drone comes first");
    settings.model = Model::CameraDrone;
    select(menu, L"Flight mode");
    menu.key(Menu::Key::Right);
    check(!settings.acro, "the camera drone has no acro mode");
    settings.model = Model::Freestyle;
    select(menu, L"View");
    menu.key(Menu::Key::Right);
    check(settings.chase, "the view can be from behind");
    select(menu, L"Weather");
    menu.key(Menu::Key::Left);
    check(settings.weather == 8, "the weather choice wraps around");
    for (int i = 0; i < 5; ++i) menu.key(Menu::Key::Right);
    check(settings.weather == 3, "and goes through every weather");
    settings.weather = -1;
    menu.weatherNow = 4;
    menu.key(Menu::Key::Right);
    const bool heldNow = settings.weather == 4;
    menu.key(Menu::Key::Right);
    const bool chosen = settings.weather == 0;
    menu.key(Menu::Key::Left);
    menu.key(Menu::Key::Left);
    check(heldNow && chosen && settings.weather == -1, "the weather of the moment can be locked");
    menu.weatherNow = -1;
    menu.key(Menu::Key::Down);
    menu.timeNow = 14 * 60 + 27;
    menu.key(Menu::Key::Right);
    const int locked = settings.time;
    menu.key(Menu::Key::Right);
    const int morning = settings.time;
    for (int i = 0; i < 7; ++i) menu.key(Menu::Key::Right);
    check(locked == 14 * 60 + 27 && morning == 5 * 60 && settings.time == -1, "so can the time of day, or another one chosen");
    select(menu, L"Enemies");
    menu.key(Menu::Key::Right);
    check(settings.enemies == Enemies::Curious, "enemies can be curious");
    select(menu, L"Collisions");
    menu.key(Menu::Key::Right);
    check(settings.realistic, "collisions can be made realistic");
    {
        Settings copy = settings;
        copy.realistic = false;
        copy.onlyGround = true;
        const auto file = std::filesystem::temp_directory_path() / L"botwfpv ground.ini";
        Settings again;
        check(copy.save(file.c_str()) && again.load(file.c_str()) && again.onlyGround && !again.realistic, "collisions with the ground only survive a restart");
        std::filesystem::remove(file);
    }

    const auto fits = [](const Panel& p, int w, int h) { return !p.pixels.empty() && p.width <= w && p.height <= h; };
    const Panel panel = paintPanel(menu.lines(), 1080);
    check(fits(panel, 1920, 1080) && fits(paintPanel(menu.lines(), 480), 854, 480) && fits(paintPanel(menu.lines(), 2160), 3840, 2160), "the menu fits on the screen");
    check(menu.lines().size() <= 13, "the first page stays short");
    select(menu, L"More settings");
    menu.key(Menu::Key::Accept);
    check(!select(menu, L"Flight speed") && select(menu, L"Flight model"), "Betaflight flies at its real speed");
    menu.key(Menu::Key::Right);
    check(!settings.betaflight, "the simple model can be chosen");
    select(menu, L"Flight speed");
    for (int i = 0; i < 20; ++i) menu.key(Menu::Key::Right);
    check(settings.flightSpeed == 200, "values stop at their limits");
    select(menu, L"Camera tilt");
    for (int i = 0; i < 40; ++i) menu.key(Menu::Key::Left);
    const int lowest = settings.cameraTilt;
    for (int i = 0; i < 40; ++i) menu.key(Menu::Key::Right);
    check(lowest == -90 && settings.cameraTilt == 50, "the camera looks from straight down to well ahead");
    settings.cameraTilt = -35;
    select(menu, L"Drone sounds");
    menu.key(Menu::Key::Right);
    check(settings.sounds == 80, "the drone can be made louder");
    settings.flightSpeed = 100;
    check(select(menu, L"Maximum tilt") && !select(menu, L"Rotation speed"), "only the settings of the flight mode in use");
    const Panel more = paintPanel(menu.lines(), 1080);
    menu.key(Menu::Key::Back);
    bool back = false;
    for (const Menu::Line& line : menu.lines()) back |= line.style == Menu::Style::Selected && line.label == L"More settings";
    check(menu.open() && back, "back returns to the first page, on the same line");
    menu.key(Menu::Key::Accept);
    select(menu, L"Calibrate the sticks");
    menu.key(Menu::Key::Accept);
    menu.sample({ 0.81f, -0.85f, 0.5f, 0.44f });
    const Panel calibration = paintPanel(menu.lines(), 1080);
    check(fits(calibration, 1920, 1080), "so does the calibration");
    if (directory) {
        saveBmp(panel, (std::string(directory) + "\\menu.bmp").c_str());
        saveBmp(more, (std::string(directory) + "\\more.bmp").c_str());
        saveBmp(calibration, (std::string(directory) + "\\calibration.bmp").c_str());
    }
}

// The speed option changes the speeds, not the hover.
static void testFlightSpeed() {
    float level[3] = {}, fall[3] = {}, stops[3] = {};
    bool hovers = true;
    const float choices[3] = { 0.5f, 1, 2 };
    for (int i = 0; i < 3; ++i) {
        const auto fly = [&](Sticks in, float seconds) {
            Drone drone;
            drone.speed = choices[i];
            drone.spawn(DronePose::lookingAt({}, { 0, 0, -1 }));
            for (float t = 0; t < seconds; t += 1 / 60.0f) {
                drone.beginStep(in, 1 / 60.0f);
                Ray ray;
                while (drone.nextRay(ray)) drone.rayResult(false, {});
            }
            return drone;
        };
        hovers = hovers && length(fly({}, 10).pose().pos) < 0.5f;
        Sticks forward;
        forward.pitch = 1;
        const Vec3 v = fly(forward, 30).velocity();
        level[i] = std::hypot(v.x, v.z) * 3.6f;
        Sticks down;
        down.throttle = -1;
        fall[i] = -fly(down, 30).velocity().y * 3.6f;
        Drone coasting = fly(forward, 10);
        const auto along = [&] { return std::hypot(coasting.velocity().x, coasting.velocity().z); };
        while (along() > 28 * choices[0] && coasting.pose().up.y < 0.99f) coasting.beginStep({}, 1 / 60.0f);
        const float from = along();
        for (int k = 0; k < 60; ++k) coasting.beginStep({}, 1 / 60.0f);
        stops[i] = along() / from;
        std::printf("flight speed %3.0f %%: forward %.0f km/h, falling %.0f km/h\n", choices[i] * 100, level[i], fall[i]);
    }
    check(hovers, "hovers at every flight speed");
    check(level[0] < level[1] * 0.6f && level[2] > level[1] * 1.8f, "the option really changes the speed");
    std::printf("speed left 1 s after letting go: %.2f %.2f %.2f\n", stops[0], stops[1], stops[2]);
    check(stops[2] <= stops[1] * 1.1f, "twice as fast, the air still slows it down once let go");
}

static void testHud(const char* directory) {
    HudData data;
    data.speed = 23;
    data.climb = 3;
    data.windSpeed = 8;
    bool good = true, apart = true;
    double slowest = 0, total = 0;
    int count = 0;
    for (int kind = 0; kind < 9; ++kind) {
        const int width = kind == 7 ? 1280 : kind == 8 ? 2560 : 1920, height = kind == 7 ? 960 : 1080;
        Hud hud;
        data.model = static_cast<Model>(kind % static_cast<int>(Model::Count));
        data.weather = static_cast<Weather>(kind);
        data.windAngle = kind * 0.7f;
        data.speed = 4.0f + kind * 5;
        data.power = kind / 8.0f;
        data.altitude = kind * kind * 6.0f;
        data.climb = 4.0f - kind;
        data.acro = kind & 1;
        data.realistic = kind & 2;
        data.chase = kind & 4;
        data.cameraTilt = 40 - kind * 15;
        data.struck = kind == 4;
        data.atEdge = kind == 5;
        data.bombs[0] = static_cast<BombState>(kind % 3);
        data.bombs[1] = static_cast<BombState>(kind / 3);
        data.input = static_cast<HudData::Input>(kind % 3);
        data.stickView = static_cast<StickView>(kind % 3);
        data.sticks = { 1 - kind * 0.25f, kind * 0.12f - 0.5f, 0.7f, kind == 2 ? 1.0f : -0.3f };
        const Controls controls;
        for (int i = 0; i < Controls::kActions; ++i) {
            data.names[i] = kind % 3 == 0 ? padButtonName(controls.pad[i], true) : kind % 3 == 1 ? keyName(controls.key[i], true) : kind == 5 ? L"" : L"B" + std::to_wstring(i + 1);
            data.held[i] = i == kind;
        }
        data.armed = data.model == Model::Sheikah || kind == 1;
        data.shot = kLaserShots[kind % 2 ? kLaserShotCount - 1 : kind].name;
        const RuneChoice::Has has{ data.armed, kind > 5, { data.bombs[0] == BombState::Out, data.bombs[1] == BombState::Out }, kind == 8 };
        for (int i = 0; i < static_cast<int>(Rune::Count); ++i) if (has(static_cast<Rune>(i))) data.runes |= 1u << i;
        RuneChoice power{ kind == 6 ? Rune::Lightning : kind == 7 ? Rune::Stasis : kind == 8 ? Rune::Magnesis : kind == 1 ? Rune::CubeBomb : Rune::None };
        power.settle(has);
        data.rune = power.rune;
        data.runeAtWork = kind == 8;
        data.runeRest = kind == 7 ? 0.3f : 0;
        data.lightning = kind == 6 ? 0.5f : 0;
        data.charge = kind == 6 ? 0.6f : 0;
        data.cooling = kind == 7 ? 0.4f : 0;
        std::vector<Shown> blocks;
        for (int i = 0; i < 90; ++i) {
            data.stunned = kind == 3 || kind == 4 ? std::max(0.0f, 2.2f - i / 60.0f) : 0;
            hud.update(data, 1 / 60.0f);
            const auto start = std::chrono::steady_clock::now();
            blocks = hud.paint(width, height);
            const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
            if (kind || i) slowest = std::max(slowest, ms);
            total += ms;
            ++count;
        }
        Panel screen;
        screen.width = width;
        screen.height = height;
        screen.pixels.assign(static_cast<size_t>(width) * height, 0xFF6E9A78);
        const bool weapons = data.armed || data.runes != 0;
        good = good && blocks.size() == (kind >= 3 && kind <= 5 ? 5u : 4u) + weapons + (kind % 3 ? 1u : 0u);
        for (size_t i = 0; i < blocks.size(); ++i) {
            const Shown& a = blocks[i];
            good = good && a.panel->pixels[0] >> 24 == 0 && a.x >= 0 && a.y >= 0 && a.x + a.panel->width <= width && a.y + a.panel->height <= height;
            for (size_t j = 0; j < i; ++j) {
                const Shown& b = blocks[j];
                apart = apart && (a.x >= b.x + b.panel->width || b.x >= a.x + a.panel->width || a.y >= b.y + b.panel->height || b.y >= a.y + a.panel->height);
            }
            for (int y = 0; good && y < a.panel->height; ++y) {
                for (int x = 0; x < a.panel->width; ++x) {
                    const uint32_t s = a.panel->pixels[static_cast<size_t>(y) * a.panel->width + x], alpha = s >> 24;
                    uint32_t& d = screen.pixels[static_cast<size_t>(y + a.y) * width + x + a.x];
                    uint32_t mixed = 0xFF000000;
                    for (int c = 0; c < 24; c += 8) mixed |= ((s >> c & 255) * alpha + (d >> c & 255) * (255 - alpha)) / 255 << c;
                    d = mixed;
                }
            }
        }
        if (directory) saveBmp(screen, (std::string(directory) + "\\hud" + std::to_string(kind) + ".bmp").c_str());
    }
    std::printf("flight display: %.2f ms per picture, slowest %.2f ms\n", total / count, slowest);
    check(good, "the flight display is drawn on the screen, with see-through corners");
    check(apart, "its blocks never overlap");
}

static void testLockOn(const char* directory) {
    const DronePose eye = DronePose::lookingAt({}, { 0, 0, -1 });
    const auto rank = [&](Vec3 at) { return LockOn::rank(eye, at); };
    check(rank({ 2, 0, -30 }) >= 0 && rank({ 2, 0, -30 }) < rank({ 12, 0, -30 }) && rank({ 0, 0, 30 }) < 0 && rank({ 0, 0, -200 }) < 0 && rank({}) < 0, "it locks on what is closest to the middle, in sight");
    Drone drone;
    drone.spawn(eye);
    LockOn lock;
    ChaseCamera chase;
    chase.reset(drone.pose());
    const Vec3 enemy{ 25, -8, -25 };
    Vec3 gaze;
    chase.gaze = &gaze;
    for (int i = 0; i < 180; ++i) { // 45 degrees to the right, below
        lock.update(drone.cameraPose(), &enemy, 1 / 60.0f);
        gaze = normalize(enemy - drone.pose().pos);
        drone.beginStep({ 0, lock.yaw(drone.pose()), 0, 0 }, 1 / 60.0f);
        Ray ray;
        while (drone.nextRay(ray)) drone.rayResult(false, {});
        chase.beginStep(drone, 1 / 60.0f);
        chase.rayResult(false, {});
    }
    const DronePose look = lock.look(drone.cameraPose());
    const Vec3 nose = normalize({ drone.pose().fwd.x, 0, drone.pose().fwd.z });
    check(dot(look.fwd, normalize(enemy - look.pos)) > 0.9999f && std::fabs(dot(look.fwd, look.up)) < 1e-3f && std::fabs(length(look.up) - 1) < 1e-3f, "the camera is right on it");
    check(dot(nose, normalize({ 25, 0, -25 })) > 0.99f, "the nose followed");
    check(dot(chase.pose().fwd, normalize(enemy - chase.pose().pos)) > 0.99f, "so did the camera behind the drone");
    const Vec3 below{ drone.pose().pos.x, -50, drone.pose().pos.z };
    for (int i = 0; i < 60; ++i) lock.update(drone.cameraPose(), &below, 1 / 60.0f);
    check(isFinite(lock.look(drone.cameraPose()).up) && lock.yaw(drone.pose()) == 0, "right above it, the drone doesn't spin");
    for (int i = 0; i < 60; ++i) lock.update(drone.cameraPose(), nullptr, 1 / 60.0f);
    check(dot(lock.look(drone.cameraPose()).fwd, drone.cameraPose().fwd) > 0.99999f && lock.yaw(drone.pose()) == 0, "released, the camera is the drone's again");
    const Placed frame = paintLock({ { 1, 0.5f, 20 }, 1, 21, 1, 0.87f }, 1920, 1080);
    check(!frame.panel.pixels.empty() && frame.x > 900 && frame.x + frame.panel.width < 1200 && paintLock({ { 0, 0, -5 } }, 1920, 1080).panel.pixels.empty(), "it is framed on the screen, not behind the camera");
    if (directory) saveBmp(frame.panel, (std::string(directory) + "\\lock.bmp").c_str());

    Lightning bolt;
    int strikes = 0, at = 0;
    for (int i = 0; i < 60 * 9; ++i) {
        if (bolt.update(i % 10 == 0, 1 / 60.0f)) {
            if (++strikes == 1) at = i;
        }
    }
    check(strikes == 1 && std::fabs(at / 60.0f - Lightning::kChargeTime) < 0.1f, "lightning warns first, then has to rest");
    check(Lightning::damage(0, 100) == 150 && Lightning::damage(10, 100) > 60 && Lightning::damage(15, 100) == 0 && Lightning::damage(0, 10000) == 15000, "it hurts everything around, less further away");
    check(std::fabs(Lightning::reach(100) - 15) < 0.1f && std::fabs(Lightning::boost(100) - 60) < 0.1f && Lightning::reach(10) < 8 && Lightning::boost(10) < 35
        && Lightning::reach(10000) > 80 && Lightning::boost(10000) > 350 && Lightning::damage(12, 10) == 0 && Lightning::damage(60, 10000) > 1000, "a stronger one reaches further and pushes more");
    bool fast = true;
    for (int i = 0; i < static_cast<int>(Model::Count); ++i) {
        Drone struck;
        struck.choose(static_cast<Model>(i));
        struck.spawn(eye);
        struck.bolt(Lightning::boost(100));
        for (int k = 0; k < 30; ++k) {
            struck.beginStep({}, 1 / 60.0f);
            Ray ray;
            while (struck.nextRay(ray)) struck.rayResult(false, {});
        }
        std::printf("struck by lightning: %5.1f m further after 0.5 s, still at %.0f km/h, up %.2f\n", -struck.pose().pos.z, length(struck.velocity()) * 3.6f, struck.pose().up.y);
        fast = fast && struck.pose().pos.z < -7 && struck.stunned() == 0 && struck.pose().up.y > 0.5f && std::fabs(struck.pose().pos.x) < 3;
    }
    check(fast, "it throws every drone forward, still in control");
    float thrown[2] = {};
    for (int k = 0; k < 2; ++k) {
        Drone struck;
        struck.choose(Model::Sheikah);
        struck.spawn(eye);
        struck.bolt(Lightning::boost(k ? 10000 : 100));
        float speeds[2] = {};
        for (int i = 0; i < 180; ++i) {
            struck.beginStep({}, 1 / 60.0f);
            Ray ray;
            while (struck.nextRay(ray)) struck.rayResult(false, {});
            if (i == 30) speeds[0] = length(struck.velocity());
            if (i == 90) speeds[1] = length(struck.velocity());
        }
        thrown[k] = length(struck.pose().pos - eye.pos);
        std::printf("lightning x %d: %.0f km/h after 0.5 s, %.0f after 1.5 s, %.0f m in 3 s\n", k ? 100 : 1, speeds[0] * 3.6f, speeds[1] * 3.6f, thrown[k]);
    }
    check(thrown[1] > 400 && thrown[1] > thrown[0] * 4, "a hundred times stronger, it throws it much further");

    Magnet magnet;
    bool balls = true;
    for (const char* name : { "AncientBall", "DgnObj_AncientBall_037", "IronBall", "DgnObj_IronBall_Crane", "StoneBall", "DgnObj_SpikeBall_A", "RockBall", "DgnObj_DLC_ColorfulAncientBall_Big_A", "BrokenSnowBall", "FldObj_PushRock_A_M_01", "FldObj_PushRockIron_A_M_01" }) balls = balls && Magnet::isBall(name);
    for (const char* name : { "AncientBallSwitch", "DgnObj_IronBallStopper_A_01", "FldObj_SnowBallDoor_A_02", "DgnObj_Balloon_Stay", "AssassinIronBall", "Priest_Boss_IronBall", "DragonFlameBall", "AncientBall_Kakariko", "DgnObj_BallCase_A_01" }) balls = balls && !Magnet::isBall(name);
    check(balls, "the beam knows the balls, but not what goes with them");
    check(Magnet::rank({ 0, 10, 0 }, { 1, 2, 0 }, 1.7f, 8) > 0 && Magnet::rank({ 0, 10, 0 }, { 7, 2, 0 }, 1.7f, 8) < 0 && Magnet::rank({ 0, 10, 0 }, { 0, 12, 0 }, 1.7f, 8) < 0
        && Magnet::rank({ 0, 10, 0 }, { 0, 2, 0 }, 1.7f, 2) < 0 && Magnet::rank({ 0, 30, 0 }, { 0, 2, 0 }, 1.7f, -1) < 0, "the beam only catches who is under the drone, on the same floor");
    magnet.turn(true);
    magnet.take({ 1, 0, 0 });
    Vec3 flying{ 0, 8, 0 }, feet{ 1, 0, 0 };
    float hardest = 0;
    for (int i = 0; i < 180; ++i) {
        const Vec3 speed{ i < 90 ? 0.0f : 12.0f, 0, 0 }, before = feet;
        feet = magnet.carry(flying, speed, 0.2f, 1.7f, 1 / 60.0f);
        flying = flying + speed * (1 / 60.0f);
        magnet.update(1 / 60.0f);
        hardest = std::max(hardest, length(feet - before) * 60);
    }
    check(std::fabs(feet.y - (8 - 0.2f - Magnet::kGap - 1.7f)) < 0.1f && std::fabs(feet.x - flying.x) < 1 && hardest < 25 && length(magnet.velocity() - Vec3{ 12, 0, 0 }) < 1.5f && magnet.share() == 1,
        "it lifts them, then they follow the drone");

    CameraTilt tilt;
    int angle = 20;
    bool saved = false, steady = true;
    for (int i = 0; i < 60; ++i) {
        const float was = tilt.angle();
        saved = tilt.update(i < 48 ? -1.0f : 0.0f, angle, -90, 50, 1 / 60.0f) || saved;
        steady = steady && std::fabs(tilt.angle() - was) < 1.1f;
    }
    const float after = tilt.angle();
    for (int i = 0; i < 60; ++i) saved = tilt.update(0, angle, -90, 50, 1 / 60.0f) || saved;
    std::printf("camera tilt: %.1f degrees after 0.8 s held, then %.1f\n", after, tilt.angle());
    check(steady && saved && angle < -12 && angle > -35 && std::fabs(tilt.angle() - after) < 2, "the camera turns smoothly while the button is held");
    angle = 45;
    for (int i = 0; i < 120; ++i) tilt.update(1, angle, -90, 50, 1 / 60.0f);
    check(angle == 50, "from what the menu chose, up to its limit");
}

static void testControls(const char* directory) {
    Controls c;
    check(c.setPad(RadioMap::Mode, 0x40) && c.pad[RadioMap::Mode] == 0x40 && c.setPad(RadioMap::View, 0x40) && c.pad[RadioMap::View] == 0x40 && c.pad[RadioMap::Mode] == 0x20, "two actions never share a button: they are swapped");
    check(!c.setPad(RadioMap::Mode, 0x400) && !c.setPad(99, 0x10) && !c.setKey(0, 0x75) && !c.setKey(0, 0x1B) && !c.setKey(-1, 'K') && c.setKey(0, 'K'), "the buttons and keys of the menu can't be taken");
    c = {};
    bool distinct = true, named = true;
    for (int i = 0; i < Controls::kKeys; ++i) {
        distinct = distinct && std::count(c.key, c.key + Controls::kKeys, c.key[i]) == 1;
        named = named && keyAllowed(c.key[i]) && !keyName(c.key[i]).empty() && !keyName(c.key[i], true).empty();
        if (i < Controls::kActions) named = named && padButtonAllowed(c.pad[i]) && *padButtonName(c.pad[i]);
    }
    check(distinct && named, "every action has its own key and button, with a name");
    check(c.pad[RadioMap::UseRune] == 0x2000 && c.pad[RadioMap::NextRune] == 0x200 && c.pad[RadioMap::Map] == 0x40 && c.key[RadioMap::Map] == 'N', "L uses the power, R goes to the next one, B or N opens the map");
    c.setPad(RadioMap::Lock, 0x40);
    check(c.pad[RadioMap::Lock] == 0x40 && c.pad[RadioMap::Map] == 0x80, "whoever had B before the map keeps it, the map gets the other button");

    Settings settings;
    Menu menu(settings);
    const RadioState none;
    menu.key(Menu::Key::Toggle);
    select(menu, L"More settings");
    menu.key(Menu::Key::Accept);
    select(menu, L"Field of view");
    for (int i = 0; i < 30; ++i) menu.key(Menu::Key::Right);
    const int widest = settings.fieldOfView;
    for (int i = 0; i < 30; ++i) menu.key(Menu::Key::Left);
    check(widest == 110 && settings.fieldOfView == 40, "the field of view stays reasonable");
    check(!settings.armed() && !select(menu, L"Bomb power") && !select(menu, L"Laser power"), "only the Sheikah drone is armed at first");
    settings.model = Model::Sheikah;
    check(settings.armed() && select(menu, L"Laser power"), "it always is");
    settings.model = Model::TinyWhoop;
    select(menu, L"Weapons");
    menu.key(Menu::Key::Right);
    check(settings.armAll && settings.armed(), "the others can be armed too");
    select(menu, L"Bomb power");
    for (int i = 0; i < 20; ++i) menu.key(Menu::Key::Right);
    const int strongest = settings.bombPower;
    menu.key(Menu::Key::Left);
    check(strongest == 10000 && settings.bombPower == 5000 && settings.laserPower == 100, "bombs go up to 100 times their power, without the laser");
    select(menu, L"Laser power");
    for (int i = 0; i < 20; ++i) menu.key(Menu::Key::Left);
    const int weakest = settings.laserPower;
    menu.key(Menu::Key::Right);
    check(weakest == 10 && settings.laserPower == 25, "the laser has its own");
    const auto shoots = [](int power, const char* actor) { return std::strcmp(laserShotOf(power).actor, actor) == 0; };
    check(shoots(10, "NormalArrow") && shoots(25, "NormalArrow") && shoots(50, "GuardianBeam") && shoots(300, "GuardianBeam") && shoots(500, "AncientArrow")
        && shoots(1000, "BrightArrow") && shoots(10000, "BrightArrow"), "what it shoots depends on its power");
    check(select(menu, L"What it shoots") && settings.laserShot == 0, "unless something else is chosen");
    bool every = true;
    for (int i = 1; i <= kLaserShotCount; ++i) {
        menu.key(Menu::Key::Right);
        every &= settings.laserShot == i && &laserShotOf(10000, i) == &kLaserShots[i - 1];
    }
    check(every, "everything it can shoot can be chosen, whatever the power");
    select(menu, L"Lightning power");
    menu.key(Menu::Key::Right);
    check(settings.lightningPower == 200, "so does the lightning");
    select(menu, L"Shots at once");
    std::string volleys;
    for (int i = 0; i < 4; ++i) {
        volleys += std::to_string(settings.volley);
        menu.key(Menu::Key::Right);
    }
    settings.volley = 3;
    check(volleys == "1235", "it can shoot by 2, 3 or 5");
    settings.time = 19 * 60;
    bool fits = true; // the longest page there is
    for (int i = 0; i < 32; ++i) {
        for (int height : { 480, 720, 1080, 1440, 2160 }) fits &= paintPanel(menu.lines(), height).height <= height;
        menu.key(Menu::Key::Down);
    }
    check(fits, "the longest page fits on the screen");
    select(menu, L"What it shoots");
    if (directory) saveBmp(paintPanel(menu.lines(), 1080), (std::string(directory) + "\\armed.bmp").c_str());
    settings.laserShot = 2;
    check(std::strcmp(laserShotOf(100, 2).actor, "FireArrow") == 0 && &laserShotOf(100, 99) == &laserShotOf(100), "fire arrows, for example");
    select(menu, L"Display in videos");
    menu.key(Menu::Key::Right);
    const bool sticksOnly = settings.filmView == FilmView::Sticks;
    menu.key(Menu::Key::Right);
    const bool buttonsToo = settings.filmView == FilmView::Buttons;
    menu.key(Menu::Key::Right);
    check(sticksOnly && buttonsToo && settings.filmView == FilmView::Nothing, "videos can be made with the sticks only, or without the display");
    select(menu, L"Stick display");
    menu.key(Menu::Key::Left);
    check(settings.stickView == StickView::Buttons, "sticks and buttons can be shown");
    menu.key(Menu::Key::Back);
    select(menu, L"Buttons and keys");
    menu.key(Menu::Key::Accept);
    check(menu.mapping() && menu.lines().empty(), "buttons and keys have their own page");
    const auto picture = [&](const char* name, auto change) { // looked at, and it must hold on any screen
        KeyMap map = menu.keyMap();
        change(map);
        bool holds = true;
        for (const auto [w, h] : { std::pair{ 854, 480 }, { 1280, 720 }, { 1920, 1080 }, { 3840, 2160 } }) {
            const Placed placed = paintKeyMap(map, w, h);
            holds &= !placed.panel.pixels.empty() && placed.x >= 0 && placed.y >= 0 && placed.x + placed.panel.width <= w && placed.y + placed.panel.height <= h;
        }
        const auto began = std::chrono::steady_clock::now();
        const Placed placed = paintKeyMap(map, 1920, 1080);
        std::printf("page of the buttons, %s: %.1f ms\n", name, std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - began).count());
        if (directory) saveBmp(placed.panel, (std::string(directory) + "\\" + name + ".bmp").c_str());
        check(holds, "the page of the buttons fits on the screen");
    };
    const auto go = [&](int binding) { // to a line of the page
        for (int i = 0; i < 40; ++i) {
            const KeyMap map = menu.keyMap();
            if (map.rows[map.selected].binding == binding) return true;
            menu.key(Menu::Key::Down);
        }
        return false;
    };
    const auto told = [&](const wchar_t* text) { return menu.keyMap().told.find(text) != std::wstring::npos; };
    picture("map-pad", [](KeyMap&) {});
    check(go(RadioMap::Recover), "every action is there");
    picture("map-pressed", [](KeyMap& map) { map.padHeld = 0x80 | 0x20 | 0x4000; map.padSticks = { 0.8f, -0.5f, 0, 1 }; });
    menu.key(Menu::Key::Accept);
    picture("map-asks", [](KeyMap&) {});
    menu.takeChanged();
    menu.key(Menu::Key::Down);
    menu.padButton(0x400);
    menu.keyboardKey('V');
    const bool waits = menu.choosing() && !menu.takeChanged();
    menu.padButton(0x80);
    check(waits && !menu.choosing() && settings.controls.pad[RadioMap::Recover] == 0x80 && settings.controls.pad[RadioMap::Lock] == 0x8 && told(L"Lock on") && menu.takeChanged(), "a button of the pad is chosen by pressing it, and it says who had it");
    picture("map-swapped", [](KeyMap&) {});
    menu.key(Menu::Key::Clear);
    check(settings.controls.pad[RadioMap::Recover] == 0 && menu.takeChanged() && menu.keyMap().rows[menu.keyMap().selected].bound.empty(), "an action can be left without a button");
    go(RadioMap::Launch);
    menu.key(Menu::Key::Clear);
    check(settings.controls.pad[RadioMap::Launch] == 0x1000 && !menu.takeChanged(), "but not the landing");
    go(RadioMap::Recover);
    menu.key(Menu::Key::Accept);
    menu.padButton(0x1000);
    check(menu.choosing() && settings.controls.pad[RadioMap::Launch] == 0x1000, "nor can it be taken against nothing");
    menu.padButton(0x20);
    check(!menu.choosing() && settings.controls.pad[RadioMap::Recover] == 0x20 && settings.controls.pad[RadioMap::View] == 0 && told(L"has nothing now"), "the one who had the button may have nothing left");
    {
        const wchar_t* file = L"controls_none.ini";
        Settings bare = settings, again;
        bare.controls.clearKey(RadioMap::Map);
        bare.controls.clearKey(Controls::kActions + Controls::YawLeft);
        check(bare.save(file) && again.load(file) && again.controls == bare.controls && again.controls.pad[RadioMap::View] == 0 && again.controls.key[RadioMap::Map] == 0, "which survives a restart");
        _wremove(file);
    }
    go(KeyMap::kReset);
    menu.key(Menu::Key::Accept);
    check(std::equal(std::begin(settings.controls.pad), std::end(settings.controls.pad), Controls().pad) && menu.takeChanged(), "the pad gets its default buttons back");

    go(RadioMap::Recover);
    menu.key(Menu::Key::Right);
    const KeyMap board = menu.keyMap();
    check(board.device == KeyMap::Device::Keyboard && board.rows[board.selected].binding == RadioMap::Recover && board.look() != 0 && board.look() == menu.keyMap().look(), "the keyboard is next, on the same line");
    picture("map-keyboard", [](KeyMap& map) { map.keysDown = { ' ', 'M' }; });
    menu.key(Menu::Key::Accept);
    menu.padButton(0x80);
    const bool other = menu.choosing();
    menu.keyboardKey('V');
    check(other && settings.controls.key[RadioMap::Recover] == 'V' && settings.controls.key[RadioMap::View] == 'R', "a key is chosen the same way");
    menu.key(Menu::Key::Accept);
    menu.padButton(0x40);
    check(!menu.choosing() && menu.open() && settings.controls.key[RadioMap::Recover] == 'V', "cancelling changes nothing");
    check(go(Controls::kActions + Controls::ThrottleUp), "the keys that fly are there too");
    menu.key(Menu::Key::Accept);
    menu.keyboardKey('T');
    check(settings.controls.key[Controls::kActions + Controls::ThrottleUp] == 'T', "and are chosen the same way");
    go(RadioMap::Recover);
    menu.key(Menu::Key::Right);
    menu.key(Menu::Key::Accept);
    check(menu.keyMap().device == KeyMap::Device::Radio && !menu.choosing() && told(L"Plug in"), "without a radio there is nothing to choose");
    picture("map-noradio", [](KeyMap&) {});

    RadioState radio; // one switch at a time
    radio.connected = true;
    radio.present = 0xFF;
    menu.radioMap = RadioMap::usual();
    menu.radioMap.switches[RadioMap::Launch].button = 3;
    menu.radioMap.switches[RadioMap::Recover].button = 5;
    const auto during = [&](float seconds) { for (float t = 0; t < seconds; t += 1 / 60.0f) menu.radio(radio, true, 1 / 60.0f); };
    menu.radio(radio, true, 1 / 60.0f);
    menu.key(Menu::Key::Accept);
    radio.axes[0] = 1; // a stick isn't a switch
    during(1.5f);
    const bool stick = menu.choosing();
    radio.buttons = 1 << 3;
    during(0.3f);
    radio.buttons = 0;
    during(1.5f);
    RadioMap learnt;
    check(stick && !menu.choosing() && menu.takeRadio(learnt) && learnt.complete() && learnt.switches[RadioMap::Recover].button == 3 && !learnt.switches[RadioMap::Recover].stays
        && learnt.switches[RadioMap::Launch].button == 5 && !learnt.switches[RadioMap::Mode].used(), "a switch of the radio too, the others stay");
    menu.radioMap = learnt;

    radio.name = L"RadioMaster TX16S";
    radio.buttons = 1 << 5;
    radio.axes[0] = 0.4f;
    menu.radio(radio, true, 1 / 60.0f);
    picture("map-radio", [](KeyMap& map) { map.radioSticks = { 0.2f, 0, -0.6f, 0.4f }; });
    menu.key(Menu::Key::Clear);
    check(menu.takeRadio(learnt) && !learnt.switches[RadioMap::Recover].used() && learnt.switches[RadioMap::Launch].button == 5, "a switch can be left out");
    menu.key(Menu::Key::Back);
    check(!menu.mapping() && select(menu, L"Buttons and keys"), "back to the settings");
    settings.magnet = false;
    settings.interactions = settings.allPowers = settings.linkOnFoot = true;
    const wchar_t* path = L"controls_test.ini";
    Settings read;
    check(settings.save(path) && read.load(path) && read.controls == settings.controls && read.fieldOfView == 40 && read.stickView == StickView::Buttons && read.bombPower == 5000 && read.laserPower == 25 && read.lightningPower == 200 && read.laserShot == 2 && read.armAll && read.filmView == FilmView::Nothing && read.volley == 3 && !read.magnet && read.interactions && read.allPowers && read.linkOnFoot && read.time == 19 * 60, "all of it survives a restart");
    std::FILE* file = nullptr;
    if (_wfopen_s(&file, path, L"w") == 0) {
        std::fputs("pad0=10\npad1=99\npad77=3\nkey0=27\nkey-3=70\nkey99=70\nkey=1\nfieldOfView=500\nstickDisplay=9\nbombPower=-5\nlaserShot=99\nshotsAtOnce=4\ntimeOfDay=9000\ndisplayInVideos=8\n", file);
        std::fclose(file);
        Settings damaged;
        damaged.load(path);
        check(damaged.laserShot >= 0 && damaged.laserShot <= kLaserShotCount && (damaged.volley == 3 || damaged.volley == 5 || damaged.volley == 1) && damaged.time >= -1 && damaged.time < 24 * 60
            && damaged.filmView < FilmView::Count, "a damaged shot is refused");
    }
    const Vec3 thrown = throwAt({ 0, 0, 1 }, 60, 30); // half a second later, it is where it was aimed
    check(std::fabs(thrown.y * 0.5f - 29.4f * 0.125f) < 0.01f && thrown.z == 60, "what falls is thrown a little higher");
    Vec3 ball, speed = throwAt({ 0, 0, 1 }, 80, 40, 0.7f);
    for (; ball.z < 40; ball = ball + speed * 0.001f) speed = speed + (Vec3{ 0, -29.4f, 0 } - speed * 0.7f) * 0.001f;
    check(std::fabs(ball.y) < 0.3f, "so is what the air slows down");
    if (_wfopen_s(&file, path, L"w") == 0) {
        std::fputs("padAction0=10\npadAction1=99\npadAction77=3\npad4=6\nkeyAction0=27\nkeyAction-3=70\nkeyAction99=70\nkeyAction=1\nactionKey4=70\nflyKey-2=70\nflyKey99=70\nfieldOfView=500\nstickDisplay=9\nbombPower=-5\nlaserShot=99\n", file);
        std::fclose(file);
    }
    Settings bad;
    check(bad.load(path) && bad.controls == Controls{} && bad.bombPower == 10 && bad.fieldOfView == 110 && bad.stickView == StickView::Buttons, "damaged lines are ignored");
    _wremove(path);
    menu.key(Menu::Key::Accept);
    menu.key(Menu::Key::Left);
    go(KeyMap::kReset);
    menu.key(Menu::Key::Accept);
    check(settings.controls == Controls{} && menu.takeChanged(), "and the usual ones come back");
    menu.radio(none, false, 0);
    menu.key(Menu::Key::Back);
    bool same = false;
    for (const Menu::Line& line : menu.lines()) same |= line.style == Menu::Style::Selected && line.label == L"Buttons and keys";
    check(same, "back returns to the line it came from");
}

// The Sheikah powers of the drone in flight, and how the button chooses them
static void testRunes() {
    using Has = RuneChoice::Has;
    const auto around = [](RuneChoice choice, const Has& has) { // all it can choose, until it comes back
        choice.settle(has);
        std::vector<Rune> all{ choice.rune };
        for (choice.next(has); choice.rune != all[0] && all.size() < 20; choice.next(has)) all.push_back(choice.rune);
        return all;
    };
    using enum Rune;
    check(around({}, {}) == std::vector{ None }, "a drone without weapons nor \"Interactions\" has no power");
    check(around({}, { true, false }) == std::vector{ RoundBomb, CubeBomb, Lightning }, "an armed one has both bombs and the lightning");
    check(around({}, { false, true }) == std::vector{ RoundBomb, CubeBomb, Magnesis, Stasis, Cryonis }, "with the interactions, all of them have the bombs and the runes");
    check(around({}, { true, true }) == std::vector{ RoundBomb, CubeBomb, Magnesis, Stasis, Cryonis, Lightning }, "with both, everything, one after the other");
    check(around({ Lightning }, { true, true, {}, true }) == std::vector{ Lightning, Laser, RoundBomb, CubeBomb, Magnesis, Stasis, Cryonis }, "a radio without a button for the laser finds it there");
    check(around({ CubeBomb }, { false, false, { false, true } }) == std::vector{ CubeBomb }, "a bomb already dropped can always be detonated");
    const Vec3 ice = iceUnder({ 10, 323.8f, -5 });
    check(ice.x == 10 && ice.z == -5 && std::fabs(ice.y - 323.35f) < 1e-3f, "the ice starts a little under the water, like the game's: it lifts what floats");
    const uint32_t two = Has::bit(Magnesis) | Has::bit(Cryonis);
    check(around({}, { false, true, {}, false, two }) == std::vector{ Magnesis, Cryonis } && around({}, { true, true, {}, false, two }) == std::vector{ Magnesis, Cryonis, Lightning }
        && around({}, { false, true, {}, false, 0 }) == std::vector{ None }, "Link's runes come from the shrines, the lightning doesn't");
    Sight sight;
    const bool unknown = !sight.sees(7, 1) && !sight.sees(8, 1) && sight.next() == 7 && sight.next() == 0;
    sight.tell(7, true, 1);
    sight.tell(8, false, 1);
    check(unknown && sight.sees(7, 1.05) && !sight.sees(8, 1.05) && sight.next() == 0, "what a wall hides can't be taken");
    sight.sees(7, 1.2);
    const bool again = sight.next() == 7;
    sight.tell(7, false, 1.2);
    const bool once = sight.sees(7, 1.25);
    sight.tell(7, false, 1.35);
    check(again && once && !sight.sees(7, 1.4) && !sight.sees(7, 9), "one bad look isn't enough, two are");
    RuneChoice choice{ Stasis };
    choice.settle({ true, true });
    const bool stays = choice.rune == Stasis;
    choice.settle({ true, false });
    check(stays && choice.rune == RoundBomb, "the choice stays, as long as the drone has it");

    Blackout screen;
    using Phase = Blackout::Phase;
    const auto during = [&](Phase phase, float seconds) {
        for (float t = 0; t < seconds; t += 1 / 60.0f) screen.update(phase, 1 / 60.0f);
        return screen.shown();
    };
    const bool before = during(Phase::None, 0.1f) == 1;
    const float going = during(Phase::Closing, 0.15f);
    check(before && going > 0.3f && going < 0.8f && during(Phase::Closing, 0.4f) == 0 && during(Phase::Shut, 3) == 0, "the drone goes away with the world when the screen turns black");
    const float early = during(Phase::Opening, 0.3f), late = during(Phase::Opening, 0.6f);
    check(early == 0 && late > 0.8f && during(Phase::None, 0.3f) == 1, "and comes back with it");

    const Vec3 ahead{ 0, 0, 1 };
    const float near_ = aimRank({}, ahead, { 0, 0, 10 }, 1, 28), beside = aimRank({}, ahead, { 1.5f, 0, 10 }, 1, 28);
    check(near_ >= 0 && beside > near_ && aimRank({}, ahead, { 6, 0, 10 }, 1, 28) < 0 && aimRank({}, ahead, { 0, 0, -10 }, 1, 28) < 0 && aimRank({}, ahead, { 0, 0, 40 }, 1, 28) < 0,
        "what is aimed at is ahead, near the middle and within reach");
    check(isMetal("Obj_BoxIron_A_M_01") && isMetal("Test_MetalBarrel_A") && !isMetal("Barrel") && !isMetal("Obj_LiftRockWhite_A_01"), "only metal is pulled by Magnesis");
    Vec3 box{ 0, 0, 8 };
    const Vec3 goal{ 6, 3, 9 };
    float fastest = 0;
    for (int i = 0; i < 120; ++i) {
        const Vec3 speed = magnesisPush(box, goal, {}, i / 60.0f);
        fastest = std::max(fastest, length(speed));
        box = box + speed * (1 / 60.0f);
    }
    check(length(box - goal) < 0.05f && fastest < 22.1f && length(magnesisPush({ 0, 0, 8 }, goal, {}, 0)) < 5, "Magnesis brings it where the drone looks, gently at first");
}

// The beam used as an arm
static void testArm() {
    Arm arm;
    const Vec3 home{ 0, 2, 0 }, goal{ 1, 0.5f, 2 };
    arm.update(home, 1 / 60.0f);
    check(!arm.out() && length(arm.tip() - home) < 1e-4f, "the arm stays in the drone");
    float longest = 0;
    int frames = 0;
    for (; frames < 120 && !arm.there(); ++frames) {
        arm.reach(goal, 0.4f, false);
        arm.update(home, 1 / 60.0f);
        longest = std::max(longest, length(arm.tip() - goal));
    }
    check(arm.there() && frames > 5 && frames < 45 && longest <= length(home - goal) + 0.05f, "it goes to what it wants without passing it, in less than a second");
    arm.reach(goal, 0.4f, true);
    for (int i = 0; i < 60; ++i) arm.update(home, 1 / 60.0f);
    const BeamView view = arm.shape(home);
    check(length(view.at(0) - home) < 1e-3f && length(view.at(1) - arm.tip()) < 1e-3f && view.grip > 0.99f, "its picture goes from the drone to its end");
    Arm quick = arm;
    float behind = 0;
    for (int i = 0; i < 60; ++i) {
        const Vec3 moving = goal + Vec3{ i * 0.1f, 0, 0 };
        quick.reach(moving, 0.4f, true, true);
        quick.update(home, 1 / 60.0f);
        behind = std::max(behind, length(quick.tip() - moving));
    }
    check(behind < 0.3f, "it keeps what it holds, even fast");
    arm.release();
    for (int i = 0; i < 90; ++i) arm.update(home, 1 / 60.0f);
    check(!arm.out(), "then it goes back in");

    SceneDrone scene;
    scene.begin(DronePose::lookingAt({ 0, 5, 0 }, { 0, 5, 1 }));
    for (int i = 0; i < 180; ++i) scene.update({ 1, 1.7f, 1 }, { 1, 0, 0 }, 1 / 60.0f);
    const DronePose pose = scene.pose();
    check(length(pose.pos - Vec3{ 1, 1.7f, 1 }) < 0.08f && dot(pose.fwd, { 1, 0, 0 }) > 0.97f && std::fabs(length(pose.fwd) - 1) < 1e-3f && std::fabs(dot(pose.fwd, pose.up)) < 1e-3f, "in a scene, the drone takes Link's place");
    scene.update({ 200, 0, 0 }, { 1, 0, 0 }, 1 / 60.0f);
    check(length(scene.pose().pos - Vec3{ 200, 0, 0 }) < 0.5f, "and follows it at once when the scene goes on elsewhere");
}

// The monk gives his Spirit Orb: Link's hand, measured in the game, stays out for more than two seconds.
static void testHandOut() {
    HandOut out;
    const Vec3 waist{ 0, 1, 0 }, ahead{ 0, 0, 1 }, rest{ 0.3f, 0.75f, 0.05f };
    const auto hand = [&](float far_, float high) { return out.update(rest, waist + Vec3{ -0.2f, high, far_ }, waist, ahead); };
    bool held = hand(0.35f, 0.1f) == HandOut::None && hand(0.43f, 0.12f) == HandOut::Right;
    for (const float far_ : { 0.42f, 0.41f, 0.46f, 0.41f, 0.34f }) held = held && hand(far_, 0.15f) == HandOut::Right;
    check(held, "the beam comes out once for the hand he holds out");
    check(hand(0.2f, 0.1f) == HandOut::None && hand(0.35f, 0.1f) == HandOut::None && hand(0.5f, -0.2f) == HandOut::None, "it goes back when he takes his hand back");
}

// The slate in a scene: the beam brings it to the pedestal, leaves it there, and comes back for it.
static void testSlate() {
    SlateWatch slate;
    const Vec3 waist{ 0, 1, 0 }, belt{ 0.14f, 1.08f, -0.2f }, right{ -0.3f, 1, 0 }, drone{ 0, 2, 0 }, pedestal{ 0, 1.3f, 1 };
    const float dt = 1 / 30.0f;
    const auto play = [&](Vec3 at, Vec3 left, Vec3 body, bool there, int frames) {
        for (int i = 0; i < frames; ++i) {
            slate.update(at, left, right, body);
            slate.move(there, dt);
        }
    };
    play(belt, { 0.3f, 1, 0 }, waist, false, 10);
    check(!slate.held() && !slate.laid(), "the slate is at Link's belt");
    play({ 0.2f, 1.2f, 0.4f }, { 0.2f, 1.2f, 0.4f }, waist, true, 10);
    check(slate.held() && length(slate.place(drone) - drone) < 1e-4f, "in his hand, it follows the beam");
    play(pedestal, pedestal + Vec3{ 0, 0.01f, 0 }, waist, true, 10);
    play(pedestal, pedestal + Vec3{ 0, 0.13f, 0 }, waist, true, 10);
    check(slate.laid() && slate.rests() && length(slate.place(drone) - pedestal) < 1e-4f, "on the pedestal, it stays where the game has it, even with his hand close to it");
    const Vec3 fell{ 2, 0.2f, 0 };
    play(pedestal, fell, fell, false, 30);
    check(slate.rests() && length(slate.place(drone) - pedestal) < 1e-4f, "even when he falls");
    const Vec3 higher = pedestal + Vec3{ 0, 70, 0 };
    play(higher, higher + Vec3{ 0, 0, -1 }, higher + Vec3{ 0, 0, -1.2f }, false, 5);
    check(slate.rests() && length(slate.place(drone) - higher) < 1e-4f, "and when the tower rises");
    play(higher, higher, higher + Vec3{ 0, 0, -1 }, false, 5);
    check(slate.held() && length(slate.place(drone) - higher) < 1e-3f, "it waits there for the beam");
    play(higher, higher, higher + Vec3{ 0, 0, -1 }, true, 10);
    check(length(slate.place(drone) - drone) < 1e-3f, "that takes it back");
    play(belt, { 0.3f, 1, 0 }, waist, false, 5);
    check(!slate.held() && !slate.laid(), "to his belt");
}

// What the beam throws
static void testThrow() {
    Magnet::Flight flight{ { 0, 10, 0 }, { 0, 4, 24 } };
    int frames = 0;
    for (; frames < 1000 && !flight.landed; ++frames) {
        const Vec3 from = flight.from(), look = flight.look(1 / 60.0f);
        const bool hit = from.y + look.y <= 0;
        const Vec3 where = hit ? from + look * (from.y / -look.y) : Vec3{};
        flight.step(hit, where, 1 / 60.0f);
    }
    check(flight.landed && std::fabs(flight.at.y) < 0.1f && flight.at.z > 25 && flight.at.z < 50 && flight.speed.y < -10, "an enemy that is thrown flies, and lands on the ground");
    Magnet::Flight wall{ { 0, 1, 0 }, { 0, 0, 24 } };
    for (int i = 0; i < 200 && !wall.landed; ++i) {
        const Vec3 from = wall.from(), look = wall.look(1 / 60.0f);
        const bool hit = from.z + look.z >= 5;
        wall.step(hit, hit ? from + look * ((5 - from.z) / look.z) : Vec3{}, 1 / 60.0f);
    }
    check(wall.landed && wall.at.z < 5 && wall.at.z > 4, "or stops against a wall");
}

// The boomerangs around it
static void testOrbit() {
    Orbit orbit;
    const Box box{ { -0.05f, 0, -0.5f }, { 0.05f, 1.1f, 0.5f } }; // thin along its first axis
    const Vec3 drone{ 100, 50, -20 };
    const auto middle = [&](const Orbit::One& one) { return orbit.placeOf(one, drone, box).toWorld((box.min + box.max) * 0.5f); };
    orbit.add(1, { 0, 0, 1 });
    check(orbit.has(1) && !orbit.has(2) && length(middle(orbit.ones[0]) - drone) < 0.01f, "a boomerang leaves the drone");
    bool near_ = true, flat = true, turns = true;
    for (int i = 0; i < 24; ++i) orbit.step(1 / 60.0f);
    for (int i = 0; i < 120; ++i) {
        const Vec3 before = middle(orbit.ones[0]) - drone;
        orbit.step(1 / 60.0f);
        const Vec3 at = middle(orbit.ones[0]) - drone;
        const Placement place = orbit.placeOf(orbit.ones[0], drone, box);
        near_ &= std::fabs(std::hypot(at.x, at.z) - Orbit::kRadius) < 0.01f && at.y < 0 && at.y > -0.6f;
        flat &= place.axes[0].y > 0.9f && length(cross(place.axes[0], place.axes[1]) - place.axes[2]) < 1e-3f && std::fabs(length(place.axes[1]) - 1) < 1e-3f;
        turns &= length(at - before) > 0.2f && length(at - before) < 0.4f;
    }
    check(near_ && flat && turns, "then it circles it, flat, always as far");
    for (uint32_t i = 2; i <= 3; ++i) {
        for (int k = 0; k < 24; ++k) orbit.step(1 / 60.0f);
        orbit.add(i, { 0, 0, 1 });
    }
    for (int i = 0; i < 180; ++i) orbit.step(1 / 60.0f);
    bool shared = true;
    for (int i = 0; i < 3; ++i) shared &= std::fabs(length(middle(orbit.ones[i]) - middle(orbit.ones[(i + 1) % 3])) - Orbit::kRadius * std::sqrt(3.0f)) < 0.05f;
    check(shared && !orbit.full(), "several share the ring");
    const auto first = [&] { return *std::find_if(orbit.ones.begin(), orbit.ones.end(), [](const Orbit::One& one) { return one.actor == 1; }); };
    while (!first().over()) orbit.step(1 / 60.0f);
    check(std::fabs(first().age - 10) < 0.05f && length(middle(first()) - drone) < 0.2f && !orbit.ones[0].over() + !orbit.ones[1].over() + !orbit.ones[2].over() == 2, "and each comes back after 10 seconds");
    for (uint32_t i = 4; i <= 8; ++i) orbit.add(i, { 1, 0, 0 });
    check(orbit.full(), "there is only room for 8");
}

// B lands, and also skips the scenes
static void testLandingButton() {
    ButtonGuard guard;
    const bool usual = guard.lets(5);
    guard.busy(10);
    const bool late = guard.lets(10.1f), again = guard.lets(11), more = guard.lets(12.1f), meant = guard.lets(13.1f);
    guard.busy(20);
    check(usual && !late && !again && !more && meant && guard.lets(21.3f), "the button that skips a scene doesn't land just after it, later it does");
}

static void testGesture() {
    using Kind = Gesture::Kind;
    DronePose still;
    still.pos = { 0, 5, 0 };
    still.fwd = { 0, 0, 1 };
    still.up = { 0, 1, 0 };
    const auto run = [&](Gesture& gesture, float seconds) {
        DronePose lowest = still;
        for (float t = 0; t < seconds; t += 1 / 60.0f) {
            gesture.update(1 / 60.0f);
            const DronePose now = gesture.apply(still);
            if (now.fwd.y < lowest.fwd.y) lowest = now;
        }
        return lowest;
    };
    Gesture nod, bow, bed;
    nod.begin(Kind::Greet);
    nod.end(); // the talk began: the nod goes on
    const DronePose nodded = run(nod, 1.2f), after = nod.apply(still);
    check(nodded.fwd.y < -0.3f && std::fabs(dot(nodded.fwd, nodded.up)) < 1e-4f && std::fabs(length(nodded.fwd) - 1) < 1e-4f && nod.kind() == Kind::None && length(after.fwd - still.fwd) == 0 && length(after.pos - still.pos) == 0, "the drone nods to people, then flies as before");
    bow.begin(Kind::Bow);
    run(bow, 3);
    const bool bowed = bow.apply(still).fwd.y < -0.45f;
    bow.end();
    run(bow, 2);
    check(bowed && bow.apply(still).fwd.y == 0, "it bows for as long as the prayer lasts");
    bed.begin(Kind::Settle);
    run(bed, 2);
    check(std::fabs(bed.apply(still).pos.y - 4.7f) < 0.02f && bed.apply(still).fwd.y == 0, "it settles on a bed, flat");
    bool inside = true;
    float left = 0, right = 0;
    for (float t = 0; t < 4; t += 0.01f) {
        const Vec3 at = Gesture::reads({ 2, 1, 3 }, { 1, 0, 0 }, 0.5f, t) - Vec3{ 2, 1, 3 };
        inside = inside && std::fabs(at.x) <= 0.501f && std::fabs(at.y) < 0.5f && at.z == 0;
        left = std::min(left, at.x);
        right = std::max(right, at.x);
    }
    check(inside && left < -0.45f && right > 0.45f, "the beam reads a sign from side to side, and stays on it");
    check(Gesture::usesBeam(Kind::Hold) && Gesture::usesBeam(Kind::Scan) && !Gesture::usesBeam(Kind::Greet) && !Gesture::usesBeam(Kind::Bow), "the beam is only out when something is held or read");
}

static void testSecret() {
    const auto enter = [](SecretCode& code, std::initializer_list<uint32_t> keys) {
        static float time = 100;
        uint32_t kept = 0;
        time += 10;
        for (const uint32_t key : keys) kept |= code.take(key, time += 0.2f), code.take(0, time);
        return kept;
    };
    constexpr uint32_t up = 1, down = 0x4000, left = 2, right = 0x8000, a = 0x10, b = 0x40;
    SecretCode code;
    check(enter(code, { right }) == 0 && enter(code, { b }) == 0 && enter(code, { a }) == 0 && enter(code, { up, down, left, right }) == 0, "alone, each key does what it always does");
    code.forget();
    const uint32_t kept = enter(code, { up, up, down, down, left, right, left, right, b });
    check(kept == (left | right | b) && !code.done(), "the keys of the code do nothing else");
    code.forget();
    float time = 5000;
    bool good = true;
    for (const uint32_t key : { up, up, up, down, down, left, right, left, right, b }) good = good && (code.take(key, time += 0.3f), !code.done());
    check(good && code.take(a, time += 0.3f) == a && code.done() && (code.take(0, time), !code.done()), "one more up at the start is fine, and it counts once");
    for (const uint32_t key : { up, up, down, down, left }) code.take(key, time += 0.3f);
    check(code.take(right, time += 3) == 0, "too slow: right records again");
}

static void testPlatter() {
    bool apart = true;
    for (int count = 2; count <= Platter::kMost; ++count) for (int i = 0; i < count; ++i) for (int k = 0; k < i; ++k) {
        apart = apart && length(Platter::seat(i, count, 1, 2) - Platter::seat(k, count, 1, 2)) > 0.17f;
        for (const int at : { i, k }) apart = apart && length(Platter::served(at, count, 1)) < Platter::kLid * 0.5f;
    }
    check(apart && length(Platter::seat(0, 1, 1, 0)) < 0.001f, "the food keeps apart in the beam and stays on its lid");
}

static void testPush() {
    Solid crate;
    crate.axes[0] = { 1, 0, 0 };
    crate.axes[1] = { 0, 1, 0 };
    crate.axes[2] = { 0, 0, 1 };
    crate.inverseMass = 1 / 500.0f;
    crate.inverseInertia = { 0.01f, 0.01f, 0.01f };
    const Vec3 way{ 1, 0, 0 };
    const auto pushed = [&](Vec3 at) { // for half a second, with nothing to stop it
        Solid solid = crate;
        bool never = true;
        for (int i = 0; i < 30; ++i) {
            const Vec3 blow = pushImpulse(solid, at, way, 3);
            solid.speed = solid.speed + blow * solid.inverseMass;
            solid.spin = solid.spin + cross(at - solid.center, blow) * 0.01f;
            never = never && dot(solid.speed + cross(solid.spin, at), way) < 3.01f;
        }
        return never ? solid : Solid{};
    };
    const Solid straight = pushed({ -0.5f, 0, 0 }), aside = pushed({ -0.5f, 0, 0.5f });
    check(std::fabs(straight.speed.x - 3) < 0.01f && length(straight.spin) < 1e-4f, "what the drone pushes in its middle goes at its speed, never faster");
    check(aside.inverseMass > 0 && aside.speed.x < 2.5f && aside.spin.y > 0.5f, "pushed on its edge, it turns");
    Solid wall = crate, runs = crate;
    wall.inverseMass = 0;
    runs.speed = { 5, 0, 0 };
    check(length(pushImpulse(wall, { 0, 0, 0 }, way, 3)) == 0 && length(pushImpulse(runs, { 0, 0, 0 }, way, 3)) == 0, "walls, and what already goes faster, aren't pushed");
    check(pushSpeed(0) == 1.6f && pushSpeed(4) == 4 && pushSpeed(40) == 7, "a push is never a cannon shot");
}

int testOptions() {
    testGesture();
    testPush();
    testSecret();
    testPlatter();
    testUpdraft();
    testWeather();
    testRunes();
    testArm();
    testHandOut();
    testSlate();
    testThrow();
    testOrbit();
    testLandingButton();
    testCalibration();
    char* directory = nullptr;
    size_t size = 0;
    _dupenv_s(&directory, &size, "FPV_TEST_PICTURES"); // where to put pictures of the menu, if set
    testMenu(directory);
    testLockOn(directory);
    testControls(directory);
    testFlightSpeed();
    testHud(directory);
    std::free(directory);
    return s_failures;
}

