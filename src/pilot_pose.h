#pragma once
#include <string>
#include <vector>

#include "drone.h"

// Link flying: he holds a radio in front of him, his thumbs on its sticks. Works on the bones of his skeleton once the
// game has animated them, without anything about Cemu.

// Where a bone is, in the world. Its x axis goes along it on the left side of the body, the other way on the right.
struct BoneFrame {
    Vec3 x{ 1, 0, 0 }, y{ 0, 1, 0 }, z{ 0, 0, 1 }, pos;
};

class PilotPose {
public:
    // Names and parents (-1 = none) of all the bones, parents first. False when one of those it needs is missing.
    bool learn(const std::vector<std::string>& names, const std::vector<int>& parents);
    int bones() const { return static_cast<int>(m_parents.size()); }

    // amount: 0 = as the game animated him, 1 = he holds the radio
    void hold(std::vector<BoneFrame>& bones, const Sticks& sticks, float amount) const;

    // Where his gear goes, for these bones: see goggles() and radio() in drone_model.h
    DronePose goggles(const std::vector<BoneFrame>& bones) const;
    DronePose radio(const std::vector<BoneFrame>& bones) const;

private:
    struct Side {
        int shoulder = -1, elbow = -1, wrist = -1, wristSkin = -1; // the last one softens the twist of the forearm
        int thumb[3] = { -1, -1, -1 };
        int fingers[4][3] = {};
    } m_sides[2]; // left, right
    int m_root = -1, m_chest = -1, m_head = -1;
    std::vector<int> m_parents;

    void place(std::vector<BoneFrame>& bones, int bone, const BoneFrame& where) const; // with all that hangs from it
};
