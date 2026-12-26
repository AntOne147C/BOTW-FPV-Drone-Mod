#include "settings.h"
#include "laser_shot.h"

#include <bit>
#include <cstdio>
#include <cstring>
#include <utility>
#include <vector>

void Settings::clamp() {
    weather = std::clamp(weather, -1, 8);
    time = std::clamp(time, -1, 24 * 60 - 1);
    volley = volley < 2 ? 1 : volley > 3 ? 5 : volley;
    filmView = static_cast<FilmView>(std::clamp(static_cast<int>(filmView), 0, static_cast<int>(FilmView::Count) - 1));
    enemies = static_cast<Enemies>(std::clamp(static_cast<int>(enemies), 0, static_cast<int>(Enemies::Count) - 1));
    model = static_cast<Model>(std::clamp(static_cast<int>(model), 0, static_cast<int>(Model::Count) - 1));
    flightSpeed = std::clamp(flightSpeed, 50, 200);
    weatherEffect = std::clamp(weatherEffect, 0, 200);
    cameraTilt = std::clamp(cameraTilt, kLowestTilt, kHighestTilt);
    fieldOfView = std::clamp(fieldOfView, 40, 110);
    stickView = static_cast<StickView>(std::clamp(static_cast<int>(stickView), 0, static_cast<int>(StickView::Count) - 1));
    sounds = std::clamp(sounds, 0, 100);
    bombPower = std::clamp(bombPower, 10, 10000);
    laserPower = std::clamp(laserPower, 10, 10000);
    lightningPower = std::clamp(lightningPower, 10, 10000);
    laserShot = std::clamp(laserShot, 0, kLaserShotCount);
    maxTilt = std::clamp(maxTilt, 30, 70);
    maxRate = std::clamp(maxRate, 250, 1000);
}

bool Settings::load(const wchar_t* path) {
    std::FILE* file = nullptr;
    if (_wfopen_s(&file, path, L"r") != 0) {
        return false;
    }
    std::vector<std::pair<int, int>> pads, keys;
    std::vector<int> noKeys;
    int saved = 0;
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
        else if (is("weaponsOnAllDrones")) armAll = whole != 0;
        else if (is("allPowers")) allPowers = whole != 0;
        else if (is("magnet")) magnet = whole != 0;
        else if (is("interactions")) interactions = whole != 0;
        else if (is("linkOnFoot")) linkOnFoot = whole != 0;
        else if (is("laserShot")) laserShot = whole;
        else if (is("ramming")) ramming = whole != 0;
        else if (is("realistic")) realistic = whole == 1, onlyGround = whole == 2; // 0 = simple
        else if (is("acro")) acro = whole != 0;
        else if (is("cameraTilt")) cameraTilt = whole;
        else if (is("fieldOfView")) fieldOfView = whole;
        else if (is("stickDisplay")) stickView = static_cast<StickView>(whole);
        else if (is("sounds")) sounds = whole;
        else if (is("bombPower")) bombPower = whole;
        else if (is("laserPower")) laserPower = whole;
        else if (is("lightningPower")) lightningPower = whole;
        else if (is("displayInVideos")) filmView = static_cast<FilmView>(whole);
        else if (is("timeOfDay")) time = whole;
        else if (is("shotsAtOnce")) volley = whole;
        else if (is("maxTilt")) maxTilt = whole;
        else if (is("maxRate")) maxRate = whole;
        else if (is("linkFollows")) linkFollows = whole != 0;
        else if (is("realThrottle")) realThrottle = whole != 0;
        else if (std::strncmp(line, "stick", 5) == 0 && line[5] >= '0' && line[5] < '0' + StickCalibration::kHalves && !line[6]) {
            sticks.setTravel(line[5] - '0', number);
        } else if (int i = 0; sscanf_s(line, "padAction%d", &i) == 1 && whole >= -1 && whole < 32) { // the bit, not its value. -1 = no button
            pads.push_back({ i, whole });
            saved = std::max(saved, i + 1);
        } else if (sscanf_s(line, "keyAction%d", &i) == 1) {
            keys.push_back({ i, whole });
        } else if (sscanf_s(line, "flyKey%d", &i) == 1 && i >= 0) {
            if (whole != 0) controls.setKey(Controls::kActions + i, whole);
            else noKeys.push_back(Controls::kActions + i);
        }
    }
    std::fclose(file);
    for (const auto& [i, bit] : pads) if (bit >= 0) controls.setPad(savedAction(saved, i), 1u << bit);
    for (const auto& [i, vk] : keys) if (const int action = savedAction(saved, i); action >= 0) controls.setKey(action, vk);
    // Last: the others may have been swapped with these
    for (const auto& [i, bit] : pads) if (bit < 0) controls.clearPad(savedAction(saved, i));
    for (const auto& [i, vk] : keys) if (vk == 0) controls.clearKey(savedAction(saved, i));
    for (const int index : noKeys) controls.clearKey(index);
    clamp();
    return true;
}

bool Settings::save(const wchar_t* path) const {
    std::FILE* file = nullptr;
    if (_wfopen_s(&file, path, L"w") != 0) {
        return false;
    }
    std::fprintf(file, "display=%d\ndrone=%d\nthirdPerson=%d\nflightSpeed=%d\nenemies=%d\nrealistic=%d\nweather=%d\nweatherEffect=%d\nacro=%d\ncameraTilt=%d\nmaxTilt=%d\nmaxRate=%d\nlinkFollows=%d\nrealThrottle=%d\nbetaflight=%d\nramming=%d\nsounds=%d\nfieldOfView=%d\nstickDisplay=%d\nbombPower=%d\nlaserPower=%d\ndisplayInVideos=%d\nweaponsOnAllDrones=%d\nlaserShot=%d\nlightningPower=%d\ntimeOfDay=%d\nshotsAtOnce=%d\nmagnet=%d\ninteractions=%d\nallPowers=%d\nlinkOnFoot=%d\n",
        display, static_cast<int>(model), chase, flightSpeed, static_cast<int>(enemies), onlyGround ? 2 : realistic, weather, weatherEffect, acro, cameraTilt, maxTilt, maxRate, linkFollows, realThrottle, betaflight, ramming, sounds, fieldOfView, static_cast<int>(stickView), bombPower, laserPower, static_cast<int>(filmView), armAll, laserShot, lightningPower, time, volley, magnet, interactions, allPowers, linkOnFoot);
    for (int i = 0; i < StickCalibration::kHalves; ++i) {
        std::fprintf(file, "stick%d=%.3f\n", i, sticks.travel(i));
    }
    for (int i = 0; i < Controls::kActions; ++i) std::fprintf(file, "padAction%d=%d\n", i, controls.pad[i] ? std::countr_zero(controls.pad[i]) : -1);
    for (int i = 0; i < Controls::kActions; ++i) std::fprintf(file, "keyAction%d=%d\n", i, controls.key[i]);
    for (int i = 0; i < Controls::kFly; ++i) std::fprintf(file, "flyKey%d=%d\n", i, controls.key[Controls::kActions + i]);
    return std::fclose(file) == 0;
}
