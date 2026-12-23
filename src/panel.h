#pragma once
#include <cstdint>
#include <vector>

#include "menu.h"

// The menu as a picture, drawn with GDI: no font or library to ship.
struct Panel {
    int width = 0, height = 0;
    std::vector<uint32_t> pixels; // B, G, R, A bytes, top row first
};

struct Placed {
    Panel panel;
    int x = 0, y = 0; // from the top left corner of the screen
};

// `screenHeight` sets the size. Leaves the panel empty when Windows refuses.
Panel paintPanel(const std::vector<Menu::Line>& lines, int screenHeight);
