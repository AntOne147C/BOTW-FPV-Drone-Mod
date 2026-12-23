#include "settings.h"

#include <cstdio>
#include <cstring>

void Settings::clamp() {
    weather = std::clamp(weather, -1, 8);
    enemies = static_cast<Enemies>(std::clamp(static_cast<int>(enemies), 0, static_cast<int>(Enemies::Count) - 1));
    model = static_cast<Model>(std::clamp(static_cast<int>(model), 0, static_cast<int>(Model::Count) - 1));
    flightSpeed = std::clamp(flightSpeed, 50, 200);
    weatherEffect = std::clamp(weatherEffect, 0, 200);
    cameraTilt = std::clamp(cameraTilt, -90, 50);
    sounds = std::clamp(sounds, 0, 100);
    maxTilt = std::clamp(maxTilt, 30, 70);
    maxRate = std::clamp(maxRate, 250, 1000);
}

bool Settings::load(const wchar_t* path) {
    std::FILE* file = nullptr;
    if (_wfopen_s(&file, path, L"r") != 0) {
        return false;
    }
    char line[128];
    while (std::fgets(line, sizeof line, file)) {
        char* value = std::strchr(line, '=');
        if (!value) {
            continue;
        }
        *value++ = 0;
        char* end = nullptr;
        const float number = std::strtof(value, &end);
        if (end == value || !std::isfinite(number) || std::fabs(number) > 10000) {
            continue;
        }
        const int whole = static_cast<int>(number);
        const auto is = [&](const char* key) { return std::strcmp(line, key) == 0; };
        if (is("weather")) weather = whole;
        else if (is("weatherEffect")) weatherEffect = whole;
        else if (is("display")) display = whole != 0;
        else if (is("drone")) model = static_cast<Model>(whole);
        else if (is("thirdPerson")) chase = whole != 0;
        else if (is("betaflight")) betaflight = whole != 0;
        else if (is("flightSpeed")) flightSpeed = whole;
        else if (is("enemies")) enemies = static_cast<Enemies>(whole);
        else if (is("ramming")) ramming = whole != 0;
        else if (is("realistic")) realistic = whole != 0;
        else if (is("acro")) acro = whole != 0;
        else if (is("cameraTilt")) cameraTilt = whole;
        else if (is("sounds")) sounds = whole;
        else if (is("maxTilt")) maxTilt = whole;
        else if (is("maxRate")) maxRate = whole;
        else if (is("linkFollows")) linkFollows = whole != 0;
        else if (is("realThrottle")) realThrottle = whole != 0;
        else if (std::strncmp(line, "stick", 5) == 0 && line[5] >= '0' && line[5] < '0' + StickCalibration::kHalves && !line[6]) {
            sticks.setTravel(line[5] - '0', number);
        }
    }
    std::fclose(file);
    clamp();
    return true;
}

bool Settings::save(const wchar_t* path) const {
    std::FILE* file = nullptr;
    if (_wfopen_s(&file, path, L"w") != 0) {
        return false;
    }
    std::fprintf(file, "display=%d\ndrone=%d\nthirdPerson=%d\nflightSpeed=%d\nenemies=%d\nrealistic=%d\nweather=%d\nweatherEffect=%d\nacro=%d\ncameraTilt=%d\nmaxTilt=%d\nmaxRate=%d\nlinkFollows=%d\nrealThrottle=%d\nbetaflight=%d\nramming=%d\nsounds=%d\n",
        display, static_cast<int>(model), chase, flightSpeed, static_cast<int>(enemies), realistic, weather, weatherEffect, acro, cameraTilt, maxTilt, maxRate, linkFollows, realThrottle, betaflight, ramming, sounds);
    for (int i = 0; i < StickCalibration::kHalves; ++i) {
        std::fprintf(file, "stick%d=%.3f\n", i, sticks.travel(i));
    }
    return std::fclose(file) == 0;
}
