#include "menu.h"
#include "key_map.h"

#include <algorithm>
#include <iterator>
#include <utility>

#include "laser_shot.h"
#include "lightning.h"
#include "weather.h"

std::vector<Menu::Item> Menu::items() const {
    if (m_page == Page::First) {
        return { Item::Drone, Item::View, Item::Mode, Item::Collisions, Item::Weather, Item::Time, Item::Enemies, Item::Interactions, Item::Controls, Item::More };
    }
    // Only what the drone and the flight mode in use need.
    std::vector<Item> out;
    const bool assisted = airframeOf(m_settings.model).assisted;
    if (!assisted) out.push_back(Item::Flight);
    if (assisted || !m_settings.betaflight || noBetaflight) out.push_back(Item::Speed);
    out.insert(out.end(), { Item::Camera, Item::FieldOfView });
    if (!assisted) {
        out.push_back(m_settings.acro ? Item::Rate : Item::Tilt);
    }
    out.insert(out.end(), { Item::Ramming, Item::Magnet });
    if (m_settings.interactions) out.push_back(Item::OnFoot);
    out.insert(out.end(), { Item::Powers, Item::Weapons });
    if (m_settings.armed()) out.insert(out.end(), { Item::BombPower, Item::LaserPower, Item::LaserShot, Item::Volley, Item::LightningPower });
    out.insert(out.end(), { Item::Effect, Item::Display, Item::StickView, Item::FilmDisplay, Item::Sounds });
    if (!m_settings.interactions) out.push_back(Item::Link); // else he is always with it
    out.insert(out.end(), { Item::Throttle, Item::Radio, Item::Calibrate });
    if (m_settings.sticks.calibrated()) {
        out.push_back(Item::Reset);
    }
    return out;
}

void Menu::key(Key key) {
    if (key == Key::Toggle) {
        m_open = !m_open;
        m_calibrating = m_learning = m_done = false;
        m_binding = -1;
        m_page = Page::First;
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
    if (mapping()) {
        mapKey(key);
        return;
    }
    if (m_learning) {
        if (key == Key::Back) m_learning = false;
        else if (key == Key::Accept) m_setup.skip();
        return;
    }
    const std::vector<Item> all = items();
    const int count = static_cast<int>(all.size());
    int& selected = this->selected();
    switch (key) {
        case Key::Up: selected = (selected + count - 1) % count; m_done = false; break;
        case Key::Down: selected = (selected + 1) % count; m_done = false; break;
        case Key::Left: change(all[selected], -1); break;
        case Key::Right: change(all[selected], 1); break;
        case Key::Accept: accept(all[selected]); break;
        case Key::Back:
            m_done = false;
            if (m_page == Page::First) m_open = false;
            else m_page = Page::First; // on the line it came from
            break;
        default: break;
    }
}

void Menu::accept(Item item) {
    switch (item) {
        case Item::More:
            show(Page::More);
            break;
        case Item::Controls:
            show(Page::Controls);
            m_told.clear();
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
            --selected(); // this line goes away
            break;
        default:
            change(item, 1);
            break;
    }
}

// The next of the powers to choose from, in %
static int nextPower(int power, int step) {
    static constexpr int kPowers[] = { 10, 25, 50, 100, 200, 300, 500, 1000, 2000, 5000, 10000 };
    if (step > 0) {
        for (int p : kPowers) if (p > power) return p;
        return power;
    }
    int below = kPowers[0];
    for (int p : kPowers) if (p < power) below = p;
    return below;
}

static std::wstring powerText(int percent) {
    wchar_t text[16];
    swprintf_s(text, L"× %g", percent / 100.0);
    return text;
}

// Hours to choose from, in minutes. Any other is the one it was when it was locked.
static constexpr int kHours[] = { 5 * 60, 8 * 60, 12 * 60, 16 * 60, 19 * 60, 22 * 60, 0 };
static constexpr int kHourCount = static_cast<int>(std::size(kHours));
static std::wstring hourText(int minutes) {
    wchar_t text[16];
    swprintf_s(text, L"%02d:%02d", minutes / 60, minutes % 60);
    return text;
}

// The choices are: as in the game, locked as it is now, then the others.
static int nextTime(int time, int now, int step) {
    int at = time < 0 ? 0 : 1;
    for (int i = 0; i < kHourCount; ++i) if (kHours[i] == time) at = i + 2;
    const auto next = [&] { at = (at + step + kHourCount + 2) % (kHourCount + 2); };
    next();
    if (at == 1 && now < 0) next();
    return at == 0 ? -1 : at == 1 ? now : kHours[at - 2];
}

void Menu::change(Item item, int step) {
    Settings& s = m_settings;
    switch (item) {
        case Item::Weather: {
            int at = s.weather < 0 ? 0 : m_weatherHeld ? 1 : s.weather + 2;
            const auto next = [&] { at = (at + step + 11) % 11; };
            next();
            if (at == 1 && weatherNow < 0) next();
            m_weatherHeld = at == 1;
            s.weather = at == 0 ? -1 : at == 1 ? weatherNow : at - 2;
            break;
        }
        case Item::Time: s.time = nextTime(s.time, timeNow, step); break;
        case Item::Volley:
            s.volley = step > 0 ? (s.volley == 1 ? 2 : s.volley == 2 ? 3 : s.volley == 3 ? 5 : 1) : (s.volley == 1 ? 5 : s.volley == 5 ? 3 : s.volley - 1);
            break;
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
        case Item::Collisions: { // simple, realistic, ground only
            const int kind = ((s.onlyGround ? 2 : s.realistic) + (step > 0 ? 1 : 2)) % 3;
            s.realistic = kind == 1;
            s.onlyGround = kind == 2;
            break;
        }
        case Item::Mode:
            if (airframeOf(s.model).assisted) return;
            s.acro = !s.acro;
            break;
        case Item::Flight: s.betaflight = !s.betaflight; break;
        case Item::Speed: s.flightSpeed += step * 10; break;
        case Item::Camera: s.cameraTilt += step * 5; break;
        case Item::FieldOfView: s.fieldOfView += step * 5; break;
        case Item::StickView: {
            constexpr int kCount = static_cast<int>(StickView::Count);
            s.stickView = static_cast<StickView>((static_cast<int>(s.stickView) + step + kCount) % kCount);
            break;
        }
        case Item::Tilt: s.maxTilt += step * 5; break;
        case Item::Rate: s.maxRate += step * 50; break;
        case Item::Ramming: s.ramming = !s.ramming; break;
        case Item::Magnet: s.magnet = !s.magnet; break;
        case Item::Interactions: s.interactions = !s.interactions; break;
        case Item::OnFoot: s.linkOnFoot = !s.linkOnFoot; break;
        case Item::Powers: s.allPowers = !s.allPowers; break;
        case Item::Weapons: s.armAll = !s.armAll; break;
        case Item::BombPower: s.bombPower = nextPower(s.bombPower, step); break;
        case Item::LaserPower: s.laserPower = nextPower(s.laserPower, step); break;
        case Item::LightningPower: s.lightningPower = nextPower(s.lightningPower, step); break;
        case Item::LaserShot: s.laserShot = (s.laserShot + step + kLaserShotCount + 1) % (kLaserShotCount + 1); break;
        case Item::FilmDisplay: {
            constexpr FilmView kOrder[] = { FilmView::Everything, FilmView::Sticks, FilmView::Buttons, FilmView::Nothing };
            int at = 0;
            while (kOrder[at] != s.filmView) ++at;
            s.filmView = kOrder[(at + step + 4) % 4];
            break;
        }
        case Item::Effect: s.weatherEffect += step * 25; break;
        case Item::Display: s.display = !s.display; break;
        case Item::Sounds: s.sounds += step * 10; break;
        case Item::Link: s.linkFollows = !s.linkFollows; break;
        case Item::Throttle: s.realThrottle = !s.realThrottle; break;
        case Item::More:
        case Item::Controls: if (step > 0) accept(item); return;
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

// ---- the page of the buttons and keys

static const wchar_t* bindingName(int binding);
static const wchar_t* bindingAbout(int binding);

std::vector<int> Menu::bindings() const {
    std::vector<int> out = { RadioMap::Launch, RadioMap::Mode, RadioMap::Recover, RadioMap::View, RadioMap::TiltUp, RadioMap::TiltDown, RadioMap::Record,
        RadioMap::UseRune, RadioMap::NextRune, RadioMap::Laser, RadioMap::NextShot, RadioMap::Lock, RadioMap::Magnet, RadioMap::Interact, RadioMap::Map };
    const auto device = static_cast<KeyMap::Device>(m_device);
    if (device == KeyMap::Device::Keyboard) for (int i = 0; i < Controls::kFly; ++i) out.push_back(Controls::kActions + i);
    out.push_back(device == KeyMap::Device::Radio ? KeyMap::kSetup : KeyMap::kReset);
    return out;
}

std::wstring Menu::bound(int binding) const {
    if (binding < 0) return {};
    switch (static_cast<KeyMap::Device>(m_device)) {
        case KeyMap::Device::Pad: return padButtonName(m_settings.controls.pad[binding]);
        case KeyMap::Device::Keyboard: return keyName(m_settings.controls.key[binding]);
        default: return m_radioReady ? switchName(radioMap.switches[binding]) : L"";
    }
}

void Menu::mapKey(Key key) {
    if (m_binding >= 0) {
        if (key == Key::Back) m_binding = -1;
        return;
    }
    const std::vector<int> all = bindings();
    const int count = static_cast<int>(all.size());
    int& at = selected();
    if (key != Key::Accept && key != Key::Clear) m_told.clear();
    switch (key) {
        case Key::Up: at = (at + count - 1) % count; break;
        case Key::Down: at = (at + 1) % count; break;
        case Key::Left:
        case Key::Right: { // the same line on the next device
            constexpr int kDevices = static_cast<int>(KeyMap::Device::Count);
            const int was = all[at];
            m_device = (m_device + (key == Key::Right ? 1 : kDevices - 1)) % kDevices;
            const std::vector<int> other = bindings();
            const auto same = std::find(other.begin(), other.end(), was);
            at = static_cast<int>(same != other.end() ? same - other.begin() : was < 0 ? other.size() - 1 : 0);
            break;
        }
        case Key::Accept: choose(all[at]); break;
        case Key::Clear: clear(all[at]); break;
        case Key::Back: m_page = Page::First; break;
        default: break;
    }
}

void Menu::choose(int binding) {
    m_told.clear();
    if (binding == KeyMap::kReset) {
        const Controls usual;
        const bool pad = static_cast<KeyMap::Device>(m_device) == KeyMap::Device::Pad;
        if (pad) std::copy(std::begin(usual.pad), std::end(usual.pad), m_settings.controls.pad);
        else std::copy(std::begin(usual.key), std::end(usual.key), m_settings.controls.key);
        m_told = pad ? L"The pad has its default buttons again." : L"The keyboard has its default keys again.";
        m_changed = true;
        return;
    }
    if (static_cast<KeyMap::Device>(m_device) == KeyMap::Device::Radio) {
        if (!m_radio.connected) {
            m_told = L"Plug in the radio first.";
            return;
        }
        if (binding == KeyMap::kSetup || !m_radioReady) { // the sticks come first
            m_setup.begin();
            m_learning = true;
            return;
        }
        m_setup.beginOne(radioMap, static_cast<RadioMap::Action>(binding));
    }
    m_binding = binding;
}

void Menu::clear(int binding) {
    if (binding < 0) return;
    const std::wstring was = bound(binding);
    if (was.empty()) return;
    bool done = false;
    switch (static_cast<KeyMap::Device>(m_device)) {
        case KeyMap::Device::Pad: m_changed |= done = m_settings.controls.clearPad(binding); break;
        case KeyMap::Device::Keyboard: m_changed |= done = m_settings.controls.clearKey(binding); break;
        default:
            m_setup.beginOne(radioMap, static_cast<RadioMap::Action>(binding));
            m_setup.skip();
            m_learnt = done = true;
            break;
    }
    m_told = done ? was + L" is free now." : L"This one can't be removed: there must be a way to stop. It can be changed.";
}

// `other` had what was chosen, and got what this one had. -1 = nobody
void Menu::chosen(const std::wstring& was, const std::wstring& now, int other) {
    m_told = std::wstring(bindingName(m_binding)) + L": " + now + L".";
    if (other >= 0 && other != m_binding) {
        m_told += std::wstring(L" \"") + bindingName(other) + (was.empty() ? L"\" had it, and has nothing now." : L"\" had it, and now has " + was + L".");
    }
    m_binding = -1;
    m_changed = true;
}

void Menu::padButton(uint32_t button) {
    if (!choosing()) return;
    if (static_cast<KeyMap::Device>(m_device) != KeyMap::Device::Pad) { // the pad only cancels
        if (button == 0x40) m_binding = -1; // B
        return;
    }
    Controls& c = m_settings.controls;
    const std::wstring was = bound(m_binding);
    const auto owner = std::find(std::begin(c.pad), std::end(c.pad), button);
    const int other = owner == std::end(c.pad) ? -1 : static_cast<int>(owner - std::begin(c.pad));
    if (c.setPad(m_binding, button)) chosen(was, padButtonName(button), other);
    else if (padButtonAllowed(button)) m_told = L"This button lands the drone: give \"Launch / land\" another one first.";
}

void Menu::keyboardKey(int vk) {
    if (!choosing() || static_cast<KeyMap::Device>(m_device) != KeyMap::Device::Keyboard) return;
    Controls& c = m_settings.controls;
    const std::wstring was = bound(m_binding);
    const auto owner = std::find(std::begin(c.key), std::end(c.key), vk);
    const int other = owner == std::end(c.key) ? -1 : static_cast<int>(owner - std::begin(c.key));
    if (c.setKey(m_binding, vk)) chosen(was, keyName(vk), other);
    else if (keyAllowed(vk)) m_told = L"This key launches the drone: give \"Launch / land\" another one first.";
}

KeyMap Menu::keyMap() const {
    KeyMap out;
    out.device = static_cast<KeyMap::Device>(m_device);
    for (const int binding : bindings()) {
        const std::wstring label = binding == KeyMap::kReset ? (out.device == KeyMap::Device::Pad ? L"Reset the pad to the default buttons" : L"Reset the keyboard to the default keys")
            : binding == KeyMap::kSetup ? L"Set up the sticks and all the switches" : bindingName(binding);
        out.rows.push_back({ binding, label, bound(binding), KeyMap::groupOf(binding) });
    }
    out.selected = std::clamp(m_rows[static_cast<int>(Page::Controls)], 0, static_cast<int>(out.rows.size()) - 1);
    out.choosing = choosing();
    out.told = m_told;
    const int binding = out.rows[out.selected].binding;
    out.about = out.choosing ? L"If it already does something else, the two are swapped. Pressing the same one again changes nothing."
        : binding == KeyMap::kReset ? L"The other devices keep theirs."
        : binding == KeyMap::kSetup ? L"Step by step: it asks to move each stick, then each switch." : bindingAbout(binding);
    out.help = !out.choosing ? L"Up / down: choose      Left / right: pad, keyboard or radio      A / Enter: change      X / Delete: remove      B / Backspace: back"
        : out.device == KeyMap::Device::Pad ? L"+ / Backspace: cancel" : L"B / Backspace: cancel";
    out.controls = m_settings.controls;
    out.radio = m_radio;
    out.radioReady = m_radioReady;
    out.radioMap = radioMap;
    return out;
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
    } else if (choosing() && static_cast<KeyMap::Device>(m_device) == KeyMap::Device::Radio) {
        if (!ready || !state.connected) {
            m_binding = -1;
            return;
        }
        m_setup.update(state, dt);
        if (m_setup.step() == RadioSetup::Step::Done) {
            const RadioMap::Switch& now = m_setup.map().switches[m_binding];
            int other = -1;
            for (int i = 0; i < RadioMap::kActions; ++i) {
                const RadioMap::Switch& s = radioMap.switches[i];
                if (i != m_binding && s.used() && s.button == now.button && s.axis == now.axis && s.above == now.above) other = i;
            }
            const bool changed = m_changed; // nothing of the settings
            chosen(bound(m_binding), switchName(now), other);
            m_changed = changed;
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

static const wchar_t* labelOf(int item) { // in the order of Item

    static const wchar_t* const labels[] = { L"Drone", L"View", L"Flight mode", L"Collisions", L"Weather", L"Time of day", L"Enemies", L"Interactions",
        L"Buttons and keys", L"More settings", L"Flight model", L"Flight speed", L"Camera tilt", L"Field of view", L"Maximum tilt", L"Rotation speed", L"Ramming enemies", L"Magnetic beam", L"Play as", L"Sheikah powers", L"Weapons", L"Bomb power", L"Laser power", L"What it shoots", L"Shots at once", L"Lightning power", L"Weather effect on the drone", L"Flight display", L"Stick display", L"Display in videos", L"Drone sounds",
        L"Link follows the drone", L"Throttle", L"FPV radio", L"Calibrate the sticks", L"Forget the calibration" };
    return labels[item];
}

static const wchar_t* bindingName(int binding) {
    static const wchar_t* const names[] = {
        L"Launch / land", L"Angle / Acro", L"Recover after a crash", L"Change the view", L"Use the Sheikah power", L"Next Sheikah power", L"Tilt the camera up", L"Tilt the camera down", L"Record a video", L"Laser", L"Change the ammunition", L"Lock on an enemy (hold)", L"Magnetic beam", L"Interact", L"Open the map",
        L"Throttle up", L"Throttle down", L"Turn left", L"Turn right", L"Forward", L"Backward", L"Lean left", L"Lean right" };
    return names[binding];
}

static const wchar_t* bindingAbout(int binding) {
    switch (binding) {
        case RadioMap::Launch: return L"The button of the pad only lands: before the flight, the game needs it. The key and the switch of the radio do both.";
        case RadioMap::Mode: return L"Angle levels the drone when you let go of the stick. Acro keeps its tilt, for real freestyle.";
        case RadioMap::Recover: return L"Levels the drone at once and gives you the control back.";
        case RadioMap::View: return L"What the camera of the drone sees, or the drone from behind.";
        case RadioMap::TiltUp: case RadioMap::TiltDown: return L"Hold it: the camera turns smoothly, from 50\u00B0 up to straight down.";
        case RadioMap::Record: return L"Once to start, once to stop. The video goes to your Videos folder.";
        case RadioMap::UseRune: return L"Bombs, lightning, and with \"Interactions\" on, Magnesis, Stasis and Cryonis.";
        case RadioMap::NextRune: return L"Chooses what \"Use the Sheikah power\" does. The flight display shows it.";
        case RadioMap::Laser: return L"Hold it to keep firing. It also throws what the magnetic beam holds.";
        case RadioMap::NextShot: return L"What the laser shoots next: beam, arrows, boomerangs...";
        case RadioMap::Lock: return L"Hold it: the camera stays on the enemy closest to the middle, and the nose follows.";
        case RadioMap::Magnet: return L"Turns the beam under the drone on and off. It carries the first thing it finds.";
        case RadioMap::Interact: return L"With \"Interactions\" on: does what the game proposes. The pad's A does it too.";
        case RadioMap::Map: return L"The Sheikah Slate, during the flight: the drone waits, and the pad works in the map.";
        default: return L"For flying with the keyboard. These keys work as the sticks of a pad.";
    }
}

std::wstring Menu::press(RadioMap::Action action) const {
    const std::wstring pad = padButtonName(m_settings.controls.pad[action]), key = keyName(m_settings.controls.key[action]);
    return pad.empty() && key.empty() ? L"(no button)" : pad + (pad.empty() || key.empty() ? L"" : L" / ") + key;
}

std::wstring Menu::value(Item item) const {
    const Settings& s = m_settings;
    const auto number = [](int n, const wchar_t* unit) { return std::to_wstring(n) + unit; };
    switch (item) {
        case Item::Drone: return airframeOf(s.model).name;
        case Item::View: return s.chase ? L"Third person" : L"From the drone";
        case Item::Weather: return s.weather < 0 ? L"As in the game" : (m_weatherHeld ? L"Locked: " : L"") + std::wstring(weatherName(static_cast<Weather>(s.weather)));
        case Item::Time: return s.time < 0 ? L"As in the game" : (std::find(std::begin(kHours), std::end(kHours), s.time) == std::end(kHours) ? L"Locked: " : L"") + hourText(s.time);
        case Item::Volley: return L"× " + std::to_wstring(s.volley);
        case Item::Enemies: return s.enemies == Enemies::Ignore ? L"Ignore it" : s.enemies == Enemies::Curious ? L"Curious" : L"Attack it";
        case Item::Collisions: return s.onlyGround ? L"Ground only" : s.realistic ? L"Realistic" : L"Simple";
        case Item::Mode: return airframeOf(s.model).assisted ? L"GPS" : s.acro ? L"Acro" : L"Angle";
        case Item::Flight: return s.betaflight ? L"Betaflight" : L"Simple";
        case Item::Speed: return number(s.flightSpeed, L" %");
        case Item::Camera: return number(s.cameraTilt, L"°");
        case Item::FieldOfView: return number(s.fieldOfView, L"°");
        case Item::StickView: return s.stickView == StickView::Off ? L"Off" : s.stickView == StickView::Sticks ? L"Sticks" : L"Sticks and buttons";
        case Item::Tilt: return number(s.maxTilt, L"°");
        case Item::Rate: return number(s.maxRate, L"°/s");
        case Item::Ramming: return s.ramming ? L"Hurts them" : L"Harmless";
        case Item::Magnet: return s.magnet ? L"On" : L"Off";
        case Item::Interactions: return s.interactions ? L"With the drone" : L"Off";
        case Item::OnFoot: return s.linkOnFoot ? L"Link" : L"The drone";
        case Item::Powers: return s.allPowers ? L"All of them" : L"From the shrines";
        case Item::Weapons: return s.armAll ? L"All drones" : L"Sheikah drone only";
        case Item::BombPower: return powerText(s.bombPower);
        case Item::LaserPower: return powerText(s.laserPower);
        case Item::LightningPower: return powerText(s.lightningPower);
        case Item::LaserShot: return s.laserShot ? laserShotOf(0, s.laserShot).name : L"Default";
        case Item::FilmDisplay:
            return s.filmView == FilmView::Everything ? L"Everything" : s.filmView == FilmView::Sticks ? L"Only the sticks" : s.filmView == FilmView::Buttons ? L"Sticks and buttons" : L"Nothing";
        case Item::Effect: return s.weatherEffect ? number(s.weatherEffect, L" %") : L"Off";
        case Item::Display: return s.display ? L"On" : L"Off";
        case Item::Sounds: return s.sounds ? number(s.sounds, L" %") : L"Off";
        case Item::Link: return s.linkFollows ? L"Yes" : L"No";
        case Item::Throttle: return s.realThrottle ? L"Real" : L"Centre hovers";
        case Item::Radio: return !m_radio.connected ? L"Not plugged in" : m_radioReady ? L"Ready" : L"To set up";
        case Item::Calibrate: return m_done ? L"Done" : s.sticks.calibrated() ? L"Calibrated" : L"Not done";
        case Item::More:
        case Item::Controls: return L"▸";
        default: break;
    }
    return {};
}


std::wstring Menu::describe(Item item) const {
    const Settings& s = m_settings;
    switch (item) {
        case Item::Drone: {
            const Airframe& f = airframeOf(s.model);
            const int grams = static_cast<int>(f.mass * 1000 + 0.5f), top = static_cast<int>(f.topSpeed * 3.6f + 2.5f) / 5 * 5;
            return std::to_wstring(grams) + L" g, " + std::to_wstring(top) + L" km/h. " + f.about;
        }
        case Item::View: return s.chase ? (L"The camera follows behind the drone. " + press(RadioMap::View) + L" in flight.") : L"Real FPV: you see what its camera sees. " + press(RadioMap::View) + L" in flight.";
        case Item::Weather:
            return s.weather < 0 ? L"Press right to lock it as it is now, or to choose another one." : L"It stays like this, for the whole game. Some places keep their own weather.";
        case Item::Time:
            return s.time < 0 ? L"Press right to lock it as it is now, or to choose an hour." : L"Time stands still for the whole game, even when you sleep. \"As in the game\" lets it pass again.";
        case Item::Enemies:
            return s.enemies == Enemies::Ignore ? L"Nobody notices the drone."
                : s.enemies == Enemies::Curious ? L"They hear the drone and watch it, without attacking."
                                                : L"They chase the drone, strike at it and shoot at it.";
        case Item::Collisions:
            return s.onlyGround ? L"The drone goes through everything but the ground and the water. No ramming either."
                : s.realistic ? L"Crashes make the drone tumble and fall. Blows and explosions send it flying."
                               : L"The drone bounces and flies on. Blows and explosions don't move it.";
        case Item::Mode:
            return airframeOf(s.model).assisted ? L"This drone always holds its height and its place. The other ones can do Acro."
                : (s.acro ? L"Real freestyle: it keeps its tilt when you let go. " : L"It levels itself when you let go of the stick. ") + press(RadioMap::Mode) + L" in flight.";
        case Item::Flight:
            return !s.betaflight ? L"The mod's own model: a bit easier, and its speed can be changed."
                : noBetaflight ? L"Betaflight can't start: the simple model flies. See BotwFpv.log."
                               : L"The firmware of real FPV drones, with the physics of libfpv.";
        case Item::Speed: return L"100 % is the real drone. It hovers the same way at every speed.";
        case Item::Camera: return L"Up to fly fast and still see ahead, below 0 to look down. Can be changed in flight.";
        case Item::FieldOfView: {
            const int across = static_cast<int>(std::atan(std::tan(s.fieldOfView * 0.00872665f) * 16 / 9) * 114.5916f + 0.5f);
            return L"From top to bottom; " + std::to_wstring(across) + L"° from side to side. Wider shows more and feels faster. The game's own is 50°.";
        }
        case Item::StickView: return L"Shows what your sticks do in flight, on the left, even when the flight display is off. With the buttons, also which one does what.";
        case Item::Controls: return L"A picture of the pad, of the keyboard and of the radio, with what each button does. Choose yours there.";
        case Item::More: return L"Speed, camera, handling, power of the weapons, wind, display, videos, sounds, Link, FPV radio, calibration.";
        case Item::Tilt: return L"In Angle mode, how far it leans with the stick held all the way.";
        case Item::Rate: return L"In Acro mode, how fast it turns with the stick held all the way.";
        case Item::Ramming: return L"Fly into an enemy to hurt it. The heavier and faster the drone, the harder the blow.";
        case Item::Magnet: return L"Lifts Link, an enemy, a rock, a pot or a crate from above. Pulls cranks, iron doors and heavy rocks. " + press(RadioMap::Magnet) + L": on, then again to let go. " + press(RadioMap::Laser) + L" throws it.";
        case Item::Interactions: return s.interactions ? L"The drone plays Link's part, even when it has landed: it opens, takes, talks, enters shrines, and has all the Sheikah powers. A when the game shows it, or " + press(RadioMap::Interact) + L"."
            : L"The drone only flies: no prompts, no scenes, and Link goes back to his place at the end.";
        case Item::OnFoot: return s.linkOnFoot ? L"The game as usual between two flights: Link is seen, and can be hurt. F8 changes it at any time." : L"No damage, in flight or on the ground. The drone takes off by itself after a loading or a scene. F8 changes it at any time.";
        case Item::Powers: return s.allPowers ? L"The bombs, Magnesis, Stasis, Stasis+ and Cryonis at once, even those Link doesn't have yet." : L"As in the game: the bombs, Magnesis, Stasis and Cryonis come one by one, from the terminals of their shrines.";
        case Item::Weapons: return s.armAll ? L"Every drone has the Sheikah bombs, the laser and the lightning." : L"Only the Sheikah Guardian drone has them. Choose \"All drones\" to arm the others too.";
        case Item::BombPower: return L"What the Sheikah bombs of the drone do to enemies. × 1 is the game's own damage.";
        case Item::LaserPower: return s.laserShot ? std::wstring(L"How hard each shot hits. × 1 is a real Guardian. You chose what it shoots: ") + laserShotOf(0, s.laserShot).what + L"." : std::wstring(L"× 1 is a real Guardian. At this power it shoots ") + laserShotOf(s.laserPower).what + L".";
        case Item::LightningPower: {
            const int damage = Lightning::damage(0, s.lightningPower), reach = static_cast<int>(Lightning::reach(s.lightningPower) + 0.5f), boost = static_cast<int>(Lightning::boost(s.lightningPower) * 3.6f + 5) / 10 * 10;
            return L"Up to " + std::to_wstring(damage) + L" damage, to enemies within " + std::to_wstring(reach) + L" m, and it throws the drone forward " + std::to_wstring(boost) + L" km/h faster.";
        }
        case Item::Volley: return s.volley == 1 ? L"Like a Lynel Bow, it can shoot 2, 3 or 5 at once. Works with everything it shoots." : L"Side by side, like a Lynel Bow. Each one does the full damage.";
        case Item::LaserShot: return s.laserShot && laserShotOf(0, s.laserShot).orbit ? std::wstring(L"Lizal Tri-Boomerangs, the strongest ones. Each circles the drone for 10 seconds and hits the enemies it touches. One per shot, up to 8 together.")
            : s.laserShot ? std::wstring(L"Always shoots ") + laserShotOf(0, s.laserShot).what + L", at any power. \"Default\" lets the power decide."
            : std::wstring(L"Its power decides: ") + laserShotOf(s.laserPower).what + L" for now.";
        case Item::FilmDisplay:
            return s.filmView == FilmView::Everything ? L"Videos show what you see on the screen."
                : s.filmView == FilmView::Nothing ? L"Videos show only the world and the drone. Hearts and minimap go away while you record in flight; the rest stays on your screen."
                                                  : L"Videos show the world, the drone and your sticks. The sticks also appear on your screen while you record; hearts and minimap go away.";
        case Item::Effect: return L"How hard wind and rain push the drone.";
        case Item::Display: return L"Speed, height, weather, wind and the state of the drone, around the screen. Sticks have their own setting.";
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
        default: break;
    }
    return {};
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
            L"Switch or button to use the Sheikah power", L"Switch or button for the next Sheikah power",
            L"Switch or button to tilt the camera up", L"Switch or button to tilt the camera down", L"Switch or button to record a video",
            L"Switch or button for the laser", L"Switch or button to change the ammunition",
            L"Switch or button to lock on an enemy, held", L"Switch or button for the magnetic beam", L"Switch or button to interact", L"Switch or button to open the map" };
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
    if (mapping()) return out; // see keyMap()
    out.push_back({ Style::Title, m_calibrating ? L"Stick calibration" : m_learning ? L"FPV radio" : m_page == Page::More ? L"More settings" : L"BOTW FPV", {} });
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
    if (m_page == Page::More && !status.empty()) {
        out.push_back({ Style::Status, status, {} });
    }
    const std::vector<Item> all = items();
    const int selected = m_rows[static_cast<int>(m_page)];
    for (int i = 0; i < static_cast<int>(all.size()); ++i) {
        out.push_back({ i == selected ? Style::Selected : Style::Row, labelOf(static_cast<int>(all[i])), value(all[i]), -1,
            all[i] != Item::More && all[i] != Item::Radio && all[i] != Item::Calibrate && all[i] != Item::Reset && all[i] != Item::Controls });
    }
    out.push_back({ Style::Describe, describe(all[selected]), {} });
    out.push_back({ Style::Help, m_page != Page::First ? L"B / Backspace: back     +: close" : L"D-pad or arrows: choose and change     B / Backspace: close", {} });
    return out;
}
