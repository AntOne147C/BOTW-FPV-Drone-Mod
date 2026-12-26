#pragma once
#include "airframe.h"
#include "flight_area.h"
#include "vec.h"

// A quadcopter: thrust only along its own up axis, motor lag, air drag, bounces. It knows
// nothing about Cemu, so it can be tested on its own. Collisions go through "ask the game for rays".

// Mode 2 radio, every axis -1..1.
struct Sticks {
    float throttle = 0;  // left, up = more. Centre holds altitude when level
    float yaw = 0;       // left, right = turn right
    float pitch = 0;     // right, up = nose down, so forward
    float roll = 0;      // right, right = roll right
};

// What the drone flies in
struct Air {
    Vec3 wind;       // m/s
    float lift = 0;  // m/s, the part of it that rises above a fire: the drones that hold their height let it lift them
    Vec3 twist;      // turbulence pushing on the rotations: pitch, roll, yaw in rad/s
    float rain = 0;  // 0..1, water on the props and on the frame
};

enum class FlightMode {
    Angle, // sticks set the tilt, the drone levels itself when released
    Acro,  // sticks set rotation speeds, like real freestyle flying
};

struct DronePose {
    Vec3 pos;
    Vec3 fwd{ 0, 0, -1 };
    Vec3 up{ 0, 1, 0 };
    Vec3 right() const { return normalize(cross(fwd, up), { 1, 0, 0 }); }

    static DronePose lookingAt(Vec3 pos, Vec3 target);
};

struct Ray {
    Vec3 from;
    Vec3 delta;
};

class Drone;

struct Motion {
    Vec3 fwd{ 0, 0, -1 }, up{ 0, 1, 0 };
    Vec3 vel;
    Vec3 spin;        // rad/s, around the axes of the world
    float motors = 0; // 0..1
};

// Another way to fly than the simple model of Drone
class Pilot {
public:
    virtual ~Pilot() = default;
    // One frame in open air, starting from `motion`. False when it can't: the simple model does it.
    virtual bool step(const Drone& drone, const Sticks& sticks, float dt, Motion& motion) = 0;
    // The next step will be about this one: it may already be worked out, on another thread.
    virtual void prepare(const Drone&, const Sticks&, float, const Motion&) {}
};

class Drone {
public:
    void choose(Model model) { m_frame = &airframeOf(model); }
    const Airframe& frame() const { return *m_frame; }
    float radius() const { return m_frame->radius; }

    // Hovering and level, facing the same way as `view`.
    void spawn(const DronePose& view);
    // After a crash: stops and levels out in place.
    void recover();

    // What beginStep() will most likely be told soon, so that it has less to do then. Optional.
    void prepare(const Sticks& sticks, float dt);
    // One frame: beginStep(), then while nextRay() returns true, cast the ray and call rayResult().
    void beginStep(const Sticks& sticks, float dt);
    bool nextRay(Ray& out) const;
    void rayResult(bool hit, Vec3 hitPos);

    // Something hit the drone: the speed it gives, and where it touched, from the centre. Before beginStep().
    void strike(Vec3 push, Vec3 at);
    // Struck by lightning: thrown the way its nose points, on top of its speed. The air hardly slows that part: it wears
    // off by itself. Before beginStep().
    void bolt(float boost);

    // Call once the step is finished. Returns true when the drone was held at the edge.
    bool keepInside(const FlightArea& area);

    FlightMode mode = FlightMode::Angle;
    float cameraTilt = 20.0f; // degrees, camera looking above the nose
    float maxTilt = 55.0f;    // degrees, angle mode
    float maxRate = 550.0f;   // degrees/s, acro
    bool realThrottle = false; // stick down = motors idle, up = full power. Else its centre hovers
    float speed = 1.0f;       // player's choice: 2 = flies twice as fast, same handling
    bool realistic = false;   // crashes make it tumble and fall, instead of a clean bounce
    Air air;
    Pilot* pilot = nullptr;   // not for a drone that flies itself, nor while tumbling
    bool piloted() const { return m_piloted; } // it flew the last step

    const DronePose& pose() const { return m_pose; }
    DronePose cameraPose() const;
    Vec3 velocity() const { return m_vel; }
    // Speed lost in the hardest contact of the last step, in m/s.
    float impactSpeed() const { return m_impact; }
    // 0 = tumbling, 1 = in control
    float control() const;
    float stunned() const { return m_stunned; } // seconds until it is back in control
    float motors() const { return m_motors; } // 0..1, rotor speed
    Vec3 spin() const; // rad/s

private:
    enum class Phase { Sweep, NormalU, NormalV, Probe, Done };
    static constexpr int kSweepRays = 5;

    void integrate(const Sticks& sticks, float dt);
    bool letPilotFly(const Sticks& sticks, float dt);
    Vec3 airResistance() const;
    float thrustPerPower() const;
    void startSweep();
    void endSweep();
    void resolveSweep(Vec3 normal);
    void applyContact(Vec3 normal, bool bounce);
    void crash(Vec3 normal, bool bounce);
    void setSpin(Vec3 spin, float fastest);
    Vec3 sweepOffset(int index) const;

    const Airframe* m_frame = &airframeOf(Model::Freestyle);
    DronePose m_pose;
    Vec3 m_vel;
    Vec3 m_surge;                                          // the part of it that lightning gave
    float m_motors = 0;                                    // 0..1, rotor speed
    float m_ratePitch = 0, m_rateRoll = 0, m_rateYaw = 0;  // rad/s: nose up, roll right, turn right
    bool m_piloted = false;
    float m_stunned = 0;                                   // seconds of degraded control after a crash

    Phase m_phase = Phase::Done;
    float m_timeLeft = 0;     // of this step, still to travel
    int m_iterations = 0;
    int m_index = 0;          // of the current sweep ray or probe
    Vec3 m_dir, m_u, m_v;     // sweep direction and two perpendiculars
    float m_len = 0;
    float m_travel = 0;       // shortest free travel found by the sweep
    bool m_touched = false;
    Vec3 m_origin;            // start of the sweep ray that touched first
    Vec3 m_contact, m_contactU;
    float m_impact = 0;
};
