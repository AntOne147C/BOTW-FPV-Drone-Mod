// Weather, stick calibration, settings and menu.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <string>

#include "hud.h"
#include "menu.h"
#include "panel.h"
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
    for (int i = 0; i < 20; ++i) {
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
    menu.key(Menu::Key::Down);
    menu.key(Menu::Key::Right);
    check(settings.enemies == Enemies::Curious, "enemies come next");
    select(menu, L"Collisions");
    menu.key(Menu::Key::Right);
    check(settings.realistic, "collisions can be made realistic");

    const auto fits = [](const Panel& p, int w, int h) { return !p.pixels.empty() && p.width <= w && p.height <= h; };
    const Panel panel = paintPanel(menu.lines(), 1080);
    check(fits(panel, 1920, 1080) && fits(paintPanel(menu.lines(), 480), 854, 480) && fits(paintPanel(menu.lines(), 2160), 3840, 2160), "the menu fits on the screen");
    check(menu.lines().size() <= 10, "the first page stays short");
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
        data.laser = data.model == Model::Sheikah || kind == 1;
        data.charge = kind == 6 ? 0.6f : 0;
        data.cooling = kind == 7 ? 0.4f : 0;
        std::vector<Placed> blocks;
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
        good = good && blocks.size() == (kind >= 3 && kind <= 5 ? 6u : 5u);
        for (size_t i = 0; i < blocks.size(); ++i) {
            const Placed& a = blocks[i];
            good = good && a.panel.pixels[0] >> 24 == 0 && a.x >= 0 && a.y >= 0 && a.x + a.panel.width <= width && a.y + a.panel.height <= height;
            for (size_t j = 0; j < i; ++j) {
                const Placed& b = blocks[j];
                apart = apart && (a.x >= b.x + b.panel.width || b.x >= a.x + a.panel.width || a.y >= b.y + b.panel.height || b.y >= a.y + a.panel.height);
            }
            for (int y = 0; good && y < a.panel.height; ++y) {
                for (int x = 0; x < a.panel.width; ++x) {
                    const uint32_t s = a.panel.pixels[static_cast<size_t>(y) * a.panel.width + x], alpha = s >> 24;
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
int testOptions() {
    testWeather();
    testCalibration();
    char* directory = nullptr;
    size_t size = 0;
    _dupenv_s(&directory, &size, "FPV_TEST_PICTURES"); // where to put pictures of the menu, if set
    testMenu(directory);
    testFlightSpeed();
    testHud(directory);
    std::free(directory);
    return s_failures;
}
