#pragma once

#include <string>

// Full path of a file next to the DLL.
std::wstring besideDll(const wchar_t* name);

// Writes a timestamped line to BotwFpv.log, next to the DLL.
void logLine(const char* format, ...);
