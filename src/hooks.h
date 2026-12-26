#pragma once
#include <optional>
#include <vector>

#include "drone_view.h"
#include "hud.h"
#include "key_map.h"
#include "menu.h"

// Registers the functions the graphic pack's patches call. Must run before the game is loaded.
void installHooks();

// Called for every picture shown: reads the menu's keys, returns what the menu shows, nothing when closed.
struct MenuPicture {
    std::vector<Menu::Line> lines;
    std::optional<KeyMap> keys; // the page of the buttons and keys, instead of the lines
};
MenuPicture pollMenu();

// What the flight display shows. False when it must not be there.
bool pollHud(HudData& out);

// The sight of the laser. False when the drone has none.
bool pollAim(AimData& out);

// The enemy the view is locked on. False when there is none.
bool pollLock(LockData& out);

// Whether the player asked for a video since the last call: start (On), stop (Off) or change (Swap).
RadioActions::Wish takeRecordWish();
// Told whether a video is being made. Returns what it shows: all that is on the screen, or the game with nothing else or
// only the sticks over it.
enum class Filmed { Everything, Sticks, World };
Filmed filming(bool now);
void recordingStarted();
void recordingEnded(const std::wstring& path, const std::string& error); // nothing when it went well

// The drone seen from behind. False when it isn't in sight.
// window = where the picture is about to appear. To be called for each picture, before the other poll functions.
bool pollDrone(const void* window, DroneView& out, bool beforeShown = false); // beforeShown: asked while the game's picture is still being drawn
bool pollNextDrone(DroneView& view); // changes the last one into what the next picture will most likely show
// After pollDrone(), which it completes. False when the magnetic beam is off.
void pollBeams(DroneView& view, std::vector<BeamView>& beams); // from the furthest
