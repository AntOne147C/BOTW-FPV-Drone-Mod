#pragma once
#include <vector>

#include "drone_view.h"
#include "hud.h"
#include "menu.h"

// Registers the functions the graphic pack's patches call. Must run before the game is loaded.
void installHooks();

// Called for every picture shown: reads the menu's keys, returns what the menu shows, empty when closed.
std::vector<Menu::Line> pollMenu();

// What the flight display shows. False when it must not be there.
bool pollHud(HudData& out);

// The sight of the laser. False when the drone has none.
bool pollAim(AimData& out);

// Whether the player asked for a video since the last call: start (On), stop (Off) or change (Swap).
RadioActions::Wish takeRecordWish();
void recordingStarted();
void recordingEnded(const std::wstring& path, const std::string& error); // nothing when it went well

// The drone seen from behind. False when it isn't in sight.
bool pollDrone(DroneView& out);
