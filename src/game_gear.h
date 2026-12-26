#pragma once
#include <array>
#include <cstdint>
#include <vector>

#include "drone.h"
#include "gear_shape.h"

// Puts goggles on Link and a radio in his hands, drawn by the game itself, with its light and its shadows. No file is
// changed: it lends us a broken piece of a floor, that does nothing by itself, and in its memory we give it our shapes.
// A second one, see-through, casts the shadow of the drone.
class GameGear {
public:
    struct Place { DronePose pose; float size = 0; }; // 0 = hidden
    using Places = std::array<Place, GearShape::Bones>;

    static constexpr const char* kActor = "TwnObj_HyruleCastleSealCoverBreak_A_01";

    // `unit` = the model of this object, `skeleton` = its bones. Called until it answers true, the object stays hidden before.
    bool dress(uint32_t unit, uint32_t skeleton);
    // The same without its colours, for one that isn't seen. They share their shapes.
    bool shape(uint32_t skeleton);
    // Gives the floor its shapes back, before the object is removed. Safe if it is gone already.
    void undress();
    // Every time the game worked out its bones. What is hidden is as small as a point, at `where`.
    static void place(uint32_t skeleton, Vec3 where, const Places& places);

private:
    struct Change { uint32_t address, before, after; };
    std::vector<Change> m_changes; // in the floor's own data, that the game keeps for the next one
    uint32_t m_model = 0, m_unit = 0;
    int m_tries = 0;

    struct Texture { uint32_t from, ours; } m_textures[2] = {};

    void change(uint32_t address, uint32_t value);
    void paint(); // the orders about textures are the object's own, written little by little: they disappear with it
};
