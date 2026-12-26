// FPV radios: values, setup, switches, and the menu that goes with them.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>

#include "menu.h"
#include "panel.h"
#include "radio.h"

void saveBmp(const Panel& panel, const char* path);

static int s_failures = 0;
static void check(bool ok, const char* what) {
    std::printf("%s %s\n", ok ? "ok  " : "FAIL", what);
    if (!ok) ++s_failures;
}
static bool near_(float a, float b, float gap = 0.03f) { return std::fabs(a - b) < gap; }
static bool same(const Sticks& a, const Sticks& b) {
    return near_(a.throttle, b.throttle) && near_(a.yaw, b.yaw) && near_(a.pitch, b.pitch) && near_(a.roll, b.roll);
}

// A made-up radio: which axis each stick is on, which way, how far it goes.
struct Fake {
    int throttle, yaw, pitch, roll;
    float way[4], reach, offset;
    RadioState state;
    Fake(int t, int y, int p, int r, float wt, float wy, float wp, float wr, float reach_, float offset_)
        : throttle(t), yaw(y), pitch(p), roll(r), way{ wt, wy, wp, wr }, reach(reach_), offset(offset_) {
        state.connected = true;
        state.present = 0xFF;
        state.name = L"Fake radio";
        for (float& a : state.axes) a = -1; // switches down
        move({});
    }
    void move(const Sticks& s) {
        state.axes[throttle] = s.throttle * way[0] * reach + offset;
        state.axes[yaw] = s.yaw * way[1] * reach + offset;
        state.axes[pitch] = s.pitch * way[2] * reach + offset;
        state.axes[roll] = s.roll * way[3] * reach + offset;
    }
};

static void wait(Menu& menu, const RadioState& s, float seconds) {
    for (float t = 0; t < seconds; t += 1 / 60.0f) menu.radio(s, false, 1 / 60.0f);
}

static void learn(Menu& menu, Fake& fake, const char* directory) {
    const auto paint = [&](const char* name) {
        const Panel panel = paintPanel(menu.lines(), 1080);
        check(!panel.pixels.empty() && panel.width <= 1920 && panel.height <= 1080, "the setup fits on the screen");
        if (directory) saveBmp(panel, (std::string(directory) + "\\" + name).c_str());
    };
    for (int i = 0; i < 400; ++i) {
        const float a = i * 0.04f;
        const float b = std::sin(a) * 1.4f, c = std::cos(a) * 1.4f; // square gate
        fake.move({ std::clamp(b, -1.0f, 1.0f), std::clamp(c, -1.0f, 1.0f), std::clamp(b, -1.0f, 1.0f), std::clamp(c, -1.0f, 1.0f) });
        menu.radio(fake.state, false, 1 / 60.0f);
        if (i == 60) paint("radio1.bmp");
    }
    // Throttle left down, like on a real radio
    fake.move({ -1, 0, 0, 0 });
    wait(menu, fake.state, 2);
    fake.move({ 1, 0.1f, 0, 0 });
    wait(menu, fake.state, 0.5f);
    fake.move({ -1, 0, 0, 0 });
    wait(menu, fake.state, 0.5f);
    fake.move({ -1, 1, 0, 0 });
    wait(menu, fake.state, 0.5f);
    fake.move({ -1, 0, 1, 0 });
    wait(menu, fake.state, 0.5f);
    fake.move({ -1, 0, 0, 1 });
    wait(menu, fake.state, 0.5f);
    fake.move({ -1, 0, 0, 0 });
    wait(menu, fake.state, 0.5f);
    paint("radio2.bmp");
}

static void testValues() {
    // Bytes of a DJI RC 3 as published by people who looked at them: -660..660 on 16 bits
    bool good = true;
    for (const auto& range : { std::pair<long, long>{ -660, 660 }, { -32768, 32767 }, { 0, -1 }, { 0, 65535 } }) {
        good = good && radioAxis(0x2CA3, 0xFD6C, 16, range.first, range.second) == -1 && radioAxis(0x2CA3, 0, 16, range.first, range.second) == 0
            && radioAxis(0x2CA3, 660, 16, range.first, range.second) == 1 && near_(radioAxis(0x2CA3, 330, 16, range.first, range.second), 0.5f);
    }
    check(good, "DJI: full travel whatever it declares");
    check(radioAxis(0x1209, 0, 16, 0, 2047) == -1 && radioAxis(0x1209, 2047, 16, 0, 2047) == 1 && near_(radioAxis(0x1209, 1024, 16, 0, 2047), 0), "EdgeTX: 0 to 2047");
    check(radioAxis(0x0483, 0x81, 8, -127, 127) == -1 && radioAxis(0x0483, 127, 8, -127, 127) == 1, "OpenTX: signed bytes");
    check(radioAxis(1, 65535, 16, 0, -1) == 1 && radioAxis(1, 5, 16, 0, 0) == 0 && radioAxis(1, 5, 0, 0, 9) == 0, "odd ranges do no harm");
    check(knownRadio(0x2CA3, 0x1021, L"DJI Virtual Joystick") && knownRadio(0x1209, 0x4F54, L"") && knownRadio(1, 2, L"RadioMaster TX16S Joystick")
        && !knownRadio(0x046D, 0xC215, L"Logitech Extreme 3D") && gamePad(0x057E) && gamePad(0x0F0D) && !gamePad(0x2CA3) && !gamePad(0x1209), "radios are told from joysticks and pads");

    RadioState rc3;
    rc3.connected = true;
    rc3.present = 0x1F;
    rc3.axes[0] = 0.5f; // right stick, right
    rc3.axes[1] = 1;    // right stick, up
    rc3.axes[2] = -1;   // left stick, down
    rc3.axes[3] = -0.5f;
    check(same(RadioMap::usual().read(rc3), { -1, -0.49f, 1, 0.49f }), "the DJI RC 3 flies without setup");

    using Wish = RadioActions::Wish;
    RadioMap arm = RadioMap::usual(), other = RadioMap::usual(), chosen = RadioMap::usual();
    arm.useDjiButtons(0x2CA3, 0x1021);
    other.useDjiButtons(0x1209, 0x4F54);
    chosen.switches[RadioMap::View].button = 3;
    chosen.useDjiButtons(0x2CA3, 0x1021);
    RadioActions actions;
    actions.update(arm, rc3);
    rc3.buttons = 1 << 3;
    actions.update(arm, rc3);
    const bool pressed = actions.wish(RadioMap::Launch) == Wish::Swap;
    actions.update(arm, rc3);
    const bool held = actions.wish(RadioMap::Launch) == Wish::None;
    rc3.buttons = 0;
    actions.update(arm, rc3);
    check(pressed && held && actions.wish(RadioMap::Launch) == Wish::None && !other.switches[RadioMap::Launch].used()
        && !chosen.switches[RadioMap::Launch].used(), "its ARM button launches and lands, unless it has another use");
    rc3.buttons = 1 << 6; // left switch down
    actions.update(arm, rc3);
    const bool down = actions.held(RadioMap::TiltDown) && actions.wish(RadioMap::TiltDown) == Wish::Swap && !actions.held(RadioMap::TiltUp);
    actions.update(arm, rc3);
    const bool still = actions.held(RadioMap::TiltDown) && actions.wish(RadioMap::TiltDown) == Wish::None;
    rc3.buttons = 1 << 7;
    actions.update(arm, rc3);
    const bool up = !actions.held(RadioMap::TiltDown) && actions.held(RadioMap::TiltUp);
    actions.forget();
    RadioActions fresh;
    fresh.update(arm, rc3);
    fresh.update(arm, rc3);
    check(down && still && up && !fresh.held(RadioMap::TiltUp), "its left switch tilts the camera, but not where it was at the start");
}

static void testSetup(const char* directory) {
    Fake fakes[] = {
        { 2, 3, 1, 0, 1, 1, 1, 1, 1, 0 },             // DJI, EdgeTX
        { 0, 5, 4, 3, -1, 1, -1, -1, 0.8f, 0.05f },   // another order, upside down, short travel, off centre
        { 1, 0, 6, 2, -1, -1, 1, 1, 0.7f, -0.1f },
    };
    for (Fake& fake : fakes) {
        Settings settings;
        Menu menu(settings);
        menu.key(Menu::Key::Toggle);
        menu.radio(fake.state, false, 0);
        const auto go = [&](const wchar_t* label) {
            for (int i = 0; i < 32; ++i) {
                for (const auto& line : menu.lines()) if (line.style == Menu::Style::Selected && line.label == label) return;
                menu.key(Menu::Key::Down);
            }
        };
        go(L"More settings");
        menu.key(Menu::Key::Accept);
        go(L"FPV radio");
        if (directory && &fake == fakes) saveBmp(paintPanel(menu.lines(), 1080), (std::string(directory) + "\\radio0.bmp").c_str());
        menu.key(Menu::Key::Accept);
        menu.key(Menu::Key::Accept); // sticks can't be skipped
        int three = 0;               // tilt: both ends of a switch with three positions, on an axis nothing uses
        while (three == fake.throttle || three == fake.yaw || three == fake.pitch || three == fake.roll) ++three;
        fake.state.axes[three] = 0;
        learn(menu, fake, directory && &fake == fakes ? directory : nullptr);
        const int free = 7;          // an axis no fake uses for a stick
        fake.state.axes[free] = 1;   // launch: a switch that stays
        wait(menu, fake.state, 1.5f);
        fake.state.buttons = 1 << 4; // mode: a button
        wait(menu, fake.state, 0.3f);
        fake.state.buttons = 0;
        wait(menu, fake.state, 1.5f);
        menu.key(Menu::Key::Accept); // recover: none
        wait(menu, fake.state, 0.1f);
        fake.state.buttons = 1 << 9; // view
        wait(menu, fake.state, 0.3f);
        fake.state.buttons = 0;
        wait(menu, fake.state, 1.5f);
        fake.state.buttons = 1 << 10; // the power
        wait(menu, fake.state, 0.3f);
        fake.state.buttons = 0;
        wait(menu, fake.state, 1.5f);
        menu.key(Menu::Key::Accept); // the next one: none
        wait(menu, fake.state, 0.1f);
        fake.state.axes[three] = 1; // tilt up
        wait(menu, fake.state, 1.5f);
        fake.state.axes[three] = 0;
        wait(menu, fake.state, 0.5f);
        fake.state.axes[three] = -1;
        wait(menu, fake.state, 1.5f);
        fake.state.axes[three] = 0;
        menu.key(Menu::Key::Accept); // video: none
        wait(menu, fake.state, 0.1f);
        fake.state.buttons = 1 << 12; // laser
        wait(menu, fake.state, 0.3f);
        fake.state.buttons = 0;
        wait(menu, fake.state, 1.5f);
        fake.state.buttons = 1 << 13; // ammunition
        wait(menu, fake.state, 0.3f);
        fake.state.buttons = 0;
        wait(menu, fake.state, 1.5f);
        fake.state.buttons = 1 << 14; // lock
        wait(menu, fake.state, 0.3f);
        fake.state.buttons = 0;
        wait(menu, fake.state, 1.5f);
        fake.state.buttons = 1 << 15; // magnet
        wait(menu, fake.state, 0.3f);
        fake.state.buttons = 0;
        wait(menu, fake.state, 1.5f);
        menu.key(Menu::Key::Accept); // interact: none
        wait(menu, fake.state, 0.1f);
        menu.key(Menu::Key::Accept); // map: none
        wait(menu, fake.state, 0.1f);
        RadioMap map, read;
        const bool learnt = menu.takeRadio(map) && !menu.takeRadio(map) && map.complete();
        check(learnt, "the radio is learnt by moving its sticks");
        bool right = learnt;
        for (const Sticks& s : { Sticks{ 1, 0, 0, 0 }, Sticks{ -1, 1, 0, 0 }, Sticks{ 0, 0, 1, -1 }, Sticks{ 0.5f, -0.5f, -0.5f, 0.5f }, Sticks{} }) {
            fake.move(s);
            right = right && same(map.read(fake.state), s);
        }
        check(right, "every stick does the right thing, both ways");
        check(map.switches[RadioMap::Launch].axis == free && map.switches[RadioMap::Launch].stays && map.switches[RadioMap::Mode].button == 4
            && !map.switches[RadioMap::Mode].stays && !map.switches[RadioMap::Recover].used() && map.switches[RadioMap::View].button == 9
            && map.switches[RadioMap::UseRune].button == 10 && !map.switches[RadioMap::NextRune].used()
            && map.switches[RadioMap::Laser].button == 12 && map.switches[RadioMap::NextShot].button == 13
            && map.switches[RadioMap::Lock].button == 14 && map.switches[RadioMap::Magnet].button == 15 && !map.switches[RadioMap::Interact].used() && !map.switches[RadioMap::Map].used(), "switches and buttons too");
        const auto tilts = [&](float value) {
            fake.state.axes[three] = value;
            return (map.switches[RadioMap::TiltUp].on(fake.state) ? 1 : 0) - (map.switches[RadioMap::TiltDown].on(fake.state) ? 1 : 0);
        };
        const bool ends = tilts(1) == 1 && tilts(-1) == -1 && tilts(0) == 0;
        check(ends && !map.switches[RadioMap::Record].used(), "one switch tilts the camera both ways");
        const wchar_t* path = L"radio_test.ini";
        fake.move({ 0.3f, 0.6f, -0.2f, -0.9f });
        check(map.save(path) && read.load(path) && same(read.read(fake.state), map.read(fake.state)) && read.switches[RadioMap::Launch].stays, "and it is remembered");

        using Wish = RadioActions::Wish;
        RadioActions actions;
        actions.update(read, fake.state);
        check(actions.wish(RadioMap::Launch) == Wish::None, "a switch already on does nothing at start");
        fake.state.axes[free] = -1;
        actions.update(read, fake.state);
        const bool off = actions.wish(RadioMap::Launch) == Wish::Off;
        actions.update(read, fake.state);
        const bool once = actions.wish(RadioMap::Launch) == Wish::None;
        fake.state.axes[free] = 1;
        fake.state.buttons = 1 << 4;
        actions.update(read, fake.state);
        const bool on = actions.wish(RadioMap::Launch) == Wish::On && actions.wish(RadioMap::Mode) == Wish::Swap;
        fake.state.buttons = 0;
        actions.update(read, fake.state);
        const bool quiet = actions.wish(RadioMap::Mode) == Wish::None;
        fake.state.connected = false;
        actions.update(read, fake.state);
        fake.state.connected = true;
        fake.state.axes[free] = -1;
        const bool gone = actions.wish(RadioMap::Launch) == Wish::None;
        actions.update(read, fake.state);
        check(off && once && on && quiet && gone && actions.wish(RadioMap::Launch) == Wish::None, "switches act once, and not when the radio is unplugged");
        _wremove(path);
    }
    std::FILE* file = nullptr;
    if (_wfopen_s(&file, L"radio_test.ini", L"w") == 0) {
        std::fputs("stick0=99 -1 0 1 0\nstick1=1 0 0 0 0\nstick7=1 -1 0 1 0\nswitch0=50 3 0 1 1\nswitch-1=1 1 0 1 1\nstick2=nan\n", file);
        std::fclose(file);
    }
    RadioMap bad;
    check(!bad.load(L"radio_test.ini") && same(bad.read(fakes[0].state), {}), "a damaged file does no harm");
    if (_wfopen_s(&file, L"radio_test.ini", L"w") == 0) { // as v0.3.0 saved it
        for (int i = 0; i < 13; ++i) std::fprintf(file, "switch%d=%d -1 0 1 0\n", i, i);
        std::fclose(file);
    }
    RadioMap old;
    old.load(L"radio_test.ini");
    check(old.switches[RadioMap::NextShot].button == 10 && old.switches[RadioMap::Lock].button == 12 && !old.switches[RadioMap::Magnet].used(), "the switches of v0.3.0 keep what they did");
    _wremove(L"radio_test.ini");
}

static void testSource() {
    StickSource source;
    const Sticks down{ -1, 0, 0, 0 };
    source.update({}, down, true);
    check(!source.radio(), "a radio that lies there, throttle down, doesn't fly");
    source.update({}, { -0.7f, 0, 0, 0 }, true);
    check(source.radio(), "moving its sticks takes over");
    source.update({ 0.05f, 0, 0, 0 }, down, true);
    check(source.radio(), "a pad at rest doesn't disturb it");
    source.update({ 0, 0, 0.8f, 0 }, down, true);
    check(!source.radio(), "using the pad takes back");
    source.update({}, down, true);
    source.useRadio();
    source.update({}, down, true);
    const bool kept = source.radio();
    source.update({}, {}, false);
    check(kept && !source.radio(), "unplugged, the drone hovers");
}

static void testRealThrottle() {
    const auto climb = [](float stick, bool real) {
        Drone drone;
        drone.realThrottle = real;
        drone.spawn(DronePose::lookingAt({}, { 0, 0, -1 }));
        for (int i = 0; i < 90; ++i) {
            drone.beginStep({ stick, 0, 0, 0 }, 1 / 60.0f);
            Ray ray;
            while (drone.nextRay(ray)) drone.rayResult(false, {});
        }
        return drone.pose().pos.y;
    };
    const float hover = 2 / std::sqrt(airframeOf(Model::Freestyle).thrustToWeight) - 1;
    std::printf("real throttle: hovers at %.0f %% of the stick\n", (hover + 1) * 50);
    check(climb(-1, true) < -5 && climb(0, true) > 3 && std::fabs(climb(hover, true)) < 0.5f && climb(1, true) > climb(0, true), "real throttle: idle at the bottom, full power at the top");
    check(std::fabs(climb(0, false)) < 0.5f, "else the middle still hovers");
}

int testRadio() {
    char* directory = nullptr;
    size_t size = 0;
    _dupenv_s(&directory, &size, "FPV_TEST_PICTURES");
    testValues();
    testSetup(directory);
    testSource();
    testRealThrottle();
    std::free(directory);
    return s_failures;
}
