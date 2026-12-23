#pragma once
#include "radio.h"

// Looks for a radio and reads it, on its own thread. Can be plugged in or out at any time.
void startRadio();
RadioState readRadio();
// Where the setup of this radio is kept, next to the DLL
std::wstring radioFile(const RadioState& s);
