#pragma once
#include <cstdint>
#include <span>
#include <string_view>
#include <vector>

// Takes one sound out of a .bars file of the player's own game, read while it runs. Nothing of it is ever saved or shipped.
// 48000 samples per second, -1..1. Empty when it isn't there or isn't of the usual kind.
std::vector<float> soundFromBars(std::span<const uint8_t> file, std::string_view name);