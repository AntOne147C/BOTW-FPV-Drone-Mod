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

// The drone seen from behind. False when it isn't in sight.
bool pollDrone(DroneView& out);
