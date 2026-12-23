#pragma once
#include "drone.h"
#include "panel.h"

// Draws a drone in 3D over the game's picture, on the processor: it only covers a small part of the screen.
struct DroneView {
    Model model = Model::Freestyle;
    DronePose drone, camera;
    float size = 1; // times the real one
    float fieldOfView = 1.1345f; // rad, from top to bottom
    float nearest = 1, farthest = 25000; // m, what the game's depth picture covers
    float motors = 0.35f;        // 0..1
    float turned = 0;            // rad, how far the propellers went
    float ground = -1;           // m below the drone, for its shadow. Negative = none
    Vec3 sun{ 0.35f, 0.85f, 0.4f };
    float sunlight = 1;          // 0..1, direct light
    float daylight = 1;          // 0..1, light from everywhere
};

// Empty when it is out of sight. Pixels have straight alpha.
Placed drawDrone(const DroneView& view, int screenWidth, int screenHeight);
Placed drawDroneShadow(const DroneView& view, int screenWidth, int screenHeight);
