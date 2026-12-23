#include "menu.h"

#include <utility>

#include "weather.h"

std::vector<Menu::Item> Menu::items() const {
    if (!m_more) {
        return { Item::Drone, Item::View, Item::Mode, Item::Collisions, Item::Weather, Item::Enemies, Item::More };
    }
    // Only what the drone and the flight mode in use need.
    std::vector<Item> out;
    const bool assisted = airframeOf(m_settings.model).assisted;
    if (!assisted) out.push_back(Item::Flight);
    if (assisted || !m_settings.betaflight || noBetaflight) out.push_back(Item::Speed);
    out.push_back(Item::Camera);
    if (!assisted) {
        out.push_back(m_settings.acro ? Item::Rate : Item::Tilt);
    }
    out.insert(out.end(), { Item::Ramming, Item::Effect, Item::Display, Item::Sounds, Item::Link, Item::Throttle, Item::Radio, Item::Calibrate });
    if (m_settings.sticks.calibrated()) {
        out.push_back(Item::Reset);
    }
    return out;
}

void Menu::key(Key key) {
    if (key == Key::Toggle) {
        m_open = !m_open;
        m_calibrating = m_learning = m_done = m_more = false;
        return;
    }
    if (!m_open) {
        return;
    }
    if (m_calibrating) {
        if (key == Key::Accept && m_settings.sticks.complete()) {
            m_settings.sticks.end();
            m_calibrating = false;
            m_changed = m_done = true;
        } else if (key == Key::Back) {
            m_calibrating = false;
        }
        return;
    }
    if (m_learning) {
        if (key == Key::Back) m_learning = false;
        else if (key == Key::Accept) m_setup.skip();
        return;
    }
    const std::vector<Item> all = items();
    const int count = static_cast<int>(all.size());
    int& selected = m_more ? m_second : m_first;
    switch (key) {
        case Key::Up: selected = (selected + count - 1) % count; m_done = false; break;
        case Key::Down: selected = (selected + 1) % count; m_done = false; break;
        case Key::Left: change(all[selected], -1); break;
        case Key::Right: change(all[selected], 1); break;
        case Key::Accept: accept(all[selected]); break;
        case Key::Back:
            m_done = false;
            (m_more ? m_more : m_open) = false;
            break;
        case Key::Toggle: break;
    }
}

void Menu::accept(Item item) {
    switch (item) {
        case Item::More:
            m_more = true;
            m_second = 0;
            break;
        case Item::Calibrate:
            m_settings.sticks.begin();
            m_calibrating = true;
            break;
        case Item::Radio:
            if (m_radio.connected) {
                m_setup.begin();
                m_learning = true;
            }
            break;
        case Item::Reset:
            m_settings.sticks.reset();
            m_changed = true;
            --m_second; // this line goes away
            break;
        default: change(item, 1); break;
    }
}

void Menu::change(Item item, int step) {
    Settings& s = m_settings;
    switch (item) {
        case Item::Weather: s.weather = (s.weather + 1 + step + 10) % 10 - 1; break;
        case Item::Enemies: {
            constexpr int kCount = static_cast<int>(Enemies::Count);
            s.enemies = static_cast<Enemies>((static_cast<int>(s.enemies) + step + kCount) % kCount);
            break;
        }
        case Item::Drone: {
            constexpr int kCount = static_cast<int>(Model::Count);
            s.model = static_cast<Model>((static_cast<int>(s.model) + step + kCount) % kCount);
            break;
        }
        case Item::View: s.chase = !s.chase; break;
        case Item::Collisions: s.realistic = !s.realistic; break;
        case Item::Mode:
            if (airframeOf(s.model).assisted) return;
            s.acro = !s.acro;
            break;
        case Item::Flight: s.betaflight = !s.betaflight; break;
        case Item::Speed: s.flightSpeed += step * 10; break;
        case Item::Camera: s.cameraTilt += step * 5; break;
        case Item::Tilt: s.maxTilt += step * 5; break;
        case Item::Rate: s.maxRate += step * 50; break;
        case Item::Ramming: s.ramming = !s.ramming; break;
        case Item::Effect: s.weatherEffect += step * 25; break;
        case Item::Display: s.display = !s.display; break;
        case Item::Sounds: s.sounds += step * 10; break;
        case Item::Link: s.linkFollows = !s.linkFollows; break;
        case Item::Throttle: s.realThrottle = !s.realThrottle; break;
        case Item::More: if (step > 0) accept(item); return;
        default: return;
    }
    s.clamp();
    m_changed = true;
}

void Menu::sample(const Sticks& sticks) {
    if (calibrating()) {
        m_settings.sticks.sample(sticks);
    }
}

void Menu::radio(const RadioState& state, bool ready, float dt) {
    m_radio = state;
    m_radioReady = ready;
    if (m_open && m_learning) {
        m_setup.update(state, dt);
        if (m_setup.step() == RadioSetup::Step::Done) {
            m_learning = false;
            m_learnt = true;
        }
    }
}

bool Menu::takeRadio(RadioMap& out) {
    if (m_learnt) out = m_setup.map();
    return std::exchange(m_learnt, false);
}

bool Menu::takeChanged() {
    const bool changed = m_changed;
    m_changed = false;
    return changed;
}

static const wchar_t* labelOf(int item) {
    static const wchar_t* const labels[] = { L"Drone", L"View", L"Flight mode", L"Collisions", L"Weather", L"Enemies",
        L"More settings", L"Flight model", L"Flight speed", L"Camera tilt", L"Maximum tilt", L"Rotation speed", L"Ramming enemies", L"Weather effect on the drone", L"Flight display", L"Drone sounds",
        L"Link follows the drone", L"Throttle", L"FPV radio", L"Calibrate the sticks", L"Forget the calibration" };
    return labels[item];
}

std::wstring Menu::value(Item item) const {
    const Settings& s = m_settings;
    const auto number = [](int n, const wchar_t* unit) { return std::to_wstring(n) + unit; };
    switch (item) {
        case Item::Drone: return airframeOf(s.model).name;
        case Item::View: return s.chase ? L"Third person" : L"From the drone";
        case Item::Weather: return s.weather < 0 ? L"As in the game" : weatherName(static_cast<Weather>(s.weather));
        case Item::Enemies: return s.enemies == Enemies::Ignore ? L"Ignore it" : s.enemies == Enemies::Curious ? L"Curious" : L"Attack it";
        case Item::Collisions: return s.realistic ? L"Realistic" : L"Simple";
        case Item::Mode: return airframeOf(s.model).assisted ? L"GPS" : s.acro ? L"Acro" : L"Angle";
        case Item::Flight: return s.betaflight ? L"Betaflight" : L"Simple";
        case Item::Speed: return number(s.flightSpeed, L" %");
        case Item::Camera: return number(s.cameraTilt, L"°");
        case Item::Tilt: return number(s.maxTilt, L"°");
        case Item::Rate: return number(s.maxRate, L"°/s");
        case Item::Ramming: return s.ramming ? L"Hurts them" : L"Harmless";
        case Item::Effect: return s.weatherEffect ? number(s.weatherEffect, L" %") : L"Off";
        case Item::Display: return s.display ? L"On" : L"Off";
        case Item::Sounds: return s.sounds ? number(s.sounds, L" %") : L"Off";
        case Item::Link: return s.linkFollows ? L"Yes" : L"No";
        case Item::Throttle: return s.realThrottle ? L"Real" : L"Centre hovers";
        case Item::Radio: return !m_radio.connected ? L"Not plugged in" : m_radioReady ? L"Ready" : L"To set up";
        case Item::Calibrate: return m_done ? L"Done" : s.sticks.calibrated() ? L"Calibrated" : L"Not done";
        case Item::More: return L"▸";
        default: return {};
    }
}

std::wstring Menu::describe(Item item) const {
    const Settings& s = m_settings;
    switch (item) {
        case Item::Drone: {
            const Airframe& f = airframeOf(s.model);
            const int grams = static_cast<int>(f.mass * 1000 + 0.5f), top = static_cast<int>(f.topSpeed * 3.6f + 2.5f) / 5 * 5;
            return std::to_wstring(grams) + L" g, " + std::to_wstring(top) + L" km/h. " + f.about;
        }
        case Item::View: return s.chase ? L"The camera follows behind the drone. Y switches in flight." : L"Real FPV: you see what its camera sees. Y switches in flight.";
        case Item::Weather: return L"For the whole game. Some places keep their own weather.";
        case Item::Enemies:
            return s.enemies == Enemies::Ignore ? L"Nobody notices the drone."
                : s.enemies == Enemies::Curious ? L"They hear the drone and watch it, without attacking."
                                                : L"They chase the drone, strike at it and shoot at it.";
        case Item::Collisions:
            return s.realistic ? L"Crashes make the drone tumble and fall. Blows and explosions send it flying."
                               : L"The drone bounces and flies on. Blows and explosions don't move it.";
        case Item::Mode:
            return airframeOf(s.model).assisted ? L"This drone always holds its height and its place. The other ones can do Acro."
                : s.acro ? L"Real freestyle: it keeps its tilt when you let go. A switches in flight."
                          : L"It levels itself when you let go of the stick. A switches in flight.";
        case Item::Flight:
            return !s.betaflight ? L"The mod's own model: a bit easier, and its speed can be changed."
                : noBetaflight ? L"Betaflight can't start: the simple model flies. See BotwFpv.log."
                               : L"The firmware of real FPV drones, with the physics of libfpv.";
        case Item::Speed: return L"100 % is the real drone. It hovers the same way at every speed.";
        case Item::Camera: return L"Up to fly fast and still see ahead, below 0 to look down. D-pad up / down in flight, seen from the drone.";
        case Item::More: return L"Speed, handling, ramming, wind, display, sounds, Link, throttle, FPV radio, stick calibration.";
        case Item::Tilt: return L"In Angle mode, how far it leans with the stick held all the way.";
        case Item::Rate: return L"In Acro mode, how fast it turns with the stick held all the way.";
        case Item::Ramming: return L"Fly into an enemy to hurt it. The heavier and faster the drone, the harder the blow.";
        case Item::Effect: return L"How hard wind and rain push the drone.";
        case Item::Display: return L"Speed, height, weather, wind and the state of the drone, around the screen.";
        case Item::Sounds: return L"Motors, wind, crashes and beeps. The sounds of the game stay the same.";
        case Item::Link: return L"Needed to fly far away. He goes back to his place at the end.";
        case Item::Throttle:
            return s.realThrottle ? L"Stick down: motors idle. Up: full power. For radios whose stick stays where you leave it."
                                  : L"The drone holds its height when the stick is in the middle. For pads.";
        case Item::Radio:
            return !m_radio.connected ? L"Plug in a DJI RC 3, RadioMaster, TBS, Jumper... by USB, as a joystick."
                : m_radio.name + (m_radioReady ? L". A / Enter: choose its switches (launch, mode, view...) and sticks." : L". A / Enter: set up its sticks and switches (launch, mode, view...).");
        case Item::Calibrate: return L"For the pad. Do this if the drone doesn't lean as far in every direction.";
        case Item::Reset: return L"Go back to the sticks as Cemu gives them.";
    }
    return L"";
}

void Menu::addRadioSetup(std::vector<Line>& out) const {
    using Step = RadioSetup::Step;
    const Step step = m_setup.step();
    const auto text = [&](const wchar_t* line) { out.push_back({ Style::Text, line, {} }); };
    if (!m_radio.connected) {
        text(L"The radio is gone. Plug it back in.");
    } else if (step == Step::Range) {
        text(L"Slowly roll both sticks all the way around.");
        text(L"Then put them in the middle and let go.");
    } else {
        const wchar_t* asks[] = { L"", L"Push the throttle all the way up", L"Turn right: yaw stick to the right", L"Go forward: pitch stick up",
            L"Lean right: roll stick to the right", L"Switch or button to launch and land", L"Switch or button for Angle / Acro",
            L"Switch or button to recover after a crash", L"Switch or button to change the view",
            L"Switch or button for the round bomb", L"Switch or button for the cube bomb",
            L"Switch or button to tilt the camera up", L"Switch or button to tilt the camera down", L"Switch or button to record a video",
            L"Switch or button for the laser of the Sheikah drone" };
        text(asks[static_cast<int>(step)]);
        text(m_setup.canSkip() ? L"Flip it, or press it and let go." : L"and hold it for a moment.");
    }
    const wchar_t* axes[RadioState::kAxes] = { L"X", L"Y", L"Z", L"X rotation", L"Y rotation", L"Z rotation", L"Slider", L"Dial" };
    for (int i = 0; i < RadioState::kAxes; ++i) {
        if (m_radio.present >> i & 1) {
            const int percent = static_cast<int>(std::lround(step == Step::Range ? m_setup.travel(i) * 100 : m_radio.axes[i] * 100));
            out.push_back({ Style::Row, axes[i], std::to_wstring(percent) + L" %", step == Step::Range ? percent / 100.0f : (percent + 100) / 200.0f });
        }
    }
    out.push_back({ Style::Help, m_setup.canSkip() ? L"A / Enter: none     B / Backspace: cancel" : L"B / Backspace: cancel", {} });
}

std::vector<Menu::Line> Menu::lines() const {
    std::vector<Line> out;
    out.push_back({ Style::Title, m_calibrating ? L"Stick calibration" : m_learning ? L"FPV radio" : m_more ? L"More settings" : L"BOTW FPV", {} });
    if (m_calibrating) {
        out.push_back({ Style::Text, L"Slowly roll both sticks all the way around,", {} });
        out.push_back({ Style::Text, L"three times. Every gauge must fill up.", {} });
        const wchar_t* names[StickCalibration::kHalves] = {
            L"Left stick, up", L"Left stick, down",
            L"Left stick, right", L"Left stick, left",
            L"Right stick, up", L"Right stick, down",
            L"Right stick, right", L"Right stick, left" };
        for (int i = 0; i < StickCalibration::kHalves; ++i) {
            const float peak = std::min(1.0f, m_settings.sticks.peak(i));
            out.push_back({ Style::Row, names[i], std::to_wstring(static_cast<int>(peak * 100 + 0.5f)) + L" %", peak });
        }
        out.push_back({ Style::Help, m_settings.sticks.complete() ? L"A / Enter: save     B / Backspace: cancel"
                                                                  : L"B / Backspace: cancel", {} });
        return out;
    }
    if (m_learning) {
        addRadioSetup(out);
        return out;
    }
    if (m_more && !status.empty()) {
        out.push_back({ Style::Status, status, {} });
    }
    const std::vector<Item> all = items();
    const int selected = m_more ? m_second : m_first;
    for (int i = 0; i < static_cast<int>(all.size()); ++i) {
        out.push_back({ i == selected ? Style::Selected : Style::Row, labelOf(static_cast<int>(all[i])), value(all[i]), -1,
            all[i] != Item::More && all[i] != Item::Radio && all[i] != Item::Calibrate && all[i] != Item::Reset });
    }
    out.push_back({ Style::Describe, describe(all[selected]), {} });
    out.push_back({ Style::Help, m_more ? L"B / Backspace: back     +: close" : L"D-pad or arrows: choose and change     B / Backspace: close", {} });
    return out;
}
