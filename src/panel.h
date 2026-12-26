#pragma once
#include <cstdint>
#include <memory>
#include <vector>

#include "menu.h"

// The menu as a picture, drawn with GDI: no font or library to ship.
struct Panel {
    int width = 0, height = 0;
    std::vector<uint32_t> pixels; // B, G, R, A bytes, top row first
    uint64_t version = 0;         // when it isn't 0, two pictures with the same one are the same
};
uint64_t newVersion();

// A picture shown again and again, at this place from the top left corner of the screen
struct Shown {
    std::shared_ptr<const Panel> panel;
    int x = 0, y = 0;
};

// Where the points of a picture are in the game's world, so that what stands in front hides them. The picture is
// then twice as wide: its right half has the distances of the left half in its alpha.
struct Depths {
    float middle = 0, range = 0;    // m, distance = middle + (alpha - 0.5) * range
    float before = 0, after = 1e9f; // m, still shown when the world is that much closer, or further
    float sharp = 30;               // how fast it disappears then
};

struct Placed {
    Panel panel;
    int x = 0, y = 0; // from the top left corner of the screen
    bool deep = false;
    Depths depths;    // when deep
};

// `screenHeight` sets the size. Leaves the panel empty when Windows refuses.
Panel paintPanel(const std::vector<Menu::Line>& lines, int screenHeight);
