#pragma once
#include <vector>

#include "airframe.h"
#include "drone.h"
#include "vec.h"

// The 3D models, at the size of real drones. X right, Y up, Z back, in metres.
struct Mesh {
    struct Vertex {
        Vec3 pos, normal;
        int prop = -1; // turns with this propeller
    };
    struct Triangle {
        int corner[3];
        Vec3 color;      // 0..1
        float alpha = 1; // below 1 for what spins too fast to be seen
        float shine = 0;
        float glow = 0; // light of its own, 1 = its full color in the dark
    };
    struct Prop {
        Vec3 centre;
        float way = 1; // direction it turns
    };
    std::vector<Vertex> vertices;
    std::vector<Triangle> triangles; // see-through ones last
    std::vector<Prop> props;
    float reach = 0; // farthest point from the centre
};

const Mesh& meshOf(Model model);
const Mesh& madaMesh();

// What Link wears and holds during a flight, at his size. The goggles look ahead, their centre is in front of his eyes.
const Mesh& gogglesMesh();
// The radio lies flat: Y comes out of its front, Z goes towards the pilot.
const Mesh& radioMesh();
const Mesh& stickMesh(); // one of its sticks, along Y
DronePose stickPose(const DronePose& radio, bool left, const Sticks& sticks);
Vec3 stickTip(bool left, const Sticks& sticks); // where a thumb goes
