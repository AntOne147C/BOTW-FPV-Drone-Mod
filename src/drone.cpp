#include "drone.h"

#include <algorithm>

namespace {
constexpr float kDegrees = 3.14159265f / 180.0f;
constexpr float kGravity = 9.81f;

constexpr float kIdle = 0.05f;
constexpr float kRainThrustLoss = 0.03f;
constexpr float kRainPush = 0.12f;             // m/s2, downwards

// Flight controller
constexpr float kRateLag = 0.03f;              // s
constexpr float kStunnedRateLag = 0.2f;        // s
constexpr float kCenterRate = 90.0f * kDegrees;
constexpr float kYawShare = 0.64f;             // of the pitch and roll rate
constexpr float kAngleYawRate = 160.0f * kDegrees;
constexpr float kRateExpo = 0.3f;
constexpr float kLevelGain = 7.0f;             // 1/s
constexpr float kMaxLevelRate = 360.0f * kDegrees;
constexpr float kAssistedTilt = 35.0f * kDegrees;
constexpr float kAssistedYawRate = 100.0f * kDegrees;
constexpr float kAssistedBrake = 1.6f;         // 1/s, how firmly it goes to the speed asked for
constexpr float kAssistedClimb = 4.0f;         // 1/s

// Contacts
constexpr float kBounce = 0.35f;
constexpr float kBounceSpeed = 1.5f;           // m/s, below that it just lies there
constexpr float kFriction = 0.35f;
constexpr float kArm = 0.1f;                   // m, along each axis
constexpr float kSpinPerImpulse = 50.0f;       // how much a hit on an arm spins it
constexpr float kMaxImpactSpin = 15.0f;        // rad/s

// Realistic crashes, for a 5" one. A frame this small really spins faster, too fast to watch from its camera.
constexpr float kInertia = 0.02f;              // m2, per kilogram
constexpr float kArmX = 0.09f;                 // m, propellers from the centre, along each axis
constexpr float kArmY = 0.03f;
constexpr float kCrashBounce = 0.3f;
constexpr float kCrashFriction = 0.5f;
constexpr float kCrashSpeed = 2.5f;            // m/s, below that the flight controller copes
constexpr float kWorstCrash = 14.0f;           // m/s, no worse above
constexpr float kCrashSpin = 16.0f;            // rad/s
constexpr float kStrikeSpin = 20.0f;
constexpr float kTumbleLag = 0.9f;             // s, how long a spin lasts without control
constexpr float kRegain = 0.6f;                // s, control comes back progressively
constexpr float kLostPower = 0.85f;

constexpr float kSurgeTime = 1.4f;             // s, how long lightning keeps throwing it
constexpr float kSubstep = 0.002f;
constexpr int kMaxIterations = 3;
constexpr float kNormalOffset = 0.05f;         // spacing of the extra rays used to find a surface normal
constexpr float kSweepSpread = 0.8f;           // of the radius
constexpr Vec3 kProbeAxes[6] = { { 1, 0, 0 }, { -1, 0, 0 }, { 0, 1, 0 }, { 0, -1, 0 }, { 0, 0, 1 }, { 0, 0, -1 } };

// Betaflight's "actual rates" curve
float rateCurve(float stick, float center, float maxRate) {
    const float a = std::fabs(stick);
    const float expo = a * (std::pow(a, 5.0f) * kRateExpo + a * (1 - kRateExpo));
    return stick * center + std::copysign((maxRate - center) * expo, stick);
}

// Thrust follows the square of rotor speed
float hoverPower(const Airframe& frame) { return 1 / std::sqrt(frame.thrustToWeight); }
float throttleCurve(float stick, float hover) {
    return stick < 0 ? hover * (1 + stick) : hover + (1 - hover) * stick * (0.35f + 0.65f * stick);
}
}

DronePose DronePose::lookingAt(Vec3 pos, Vec3 target) {
    DronePose pose;
    pose.pos = pos;
    pose.fwd = normalize(target - pos, { 0, 0, -1 });
    const Vec3 right = normalize(cross(pose.fwd, { 0, 1, 0 }), { 1, 0, 0 });
    pose.up = normalize(cross(right, pose.fwd));
    return pose;
}

void Drone::spawn(const DronePose& view) {
    m_pose = view;
    recover();
}

void Drone::recover() {
    m_pose.fwd = normalize({ m_pose.fwd.x, 0, m_pose.fwd.z }, { 0, 0, -1 });
    m_pose.up = { 0, 1, 0 };
    m_vel = m_surge = {};
    m_motors = hoverPower(*m_frame);
    m_ratePitch = m_rateRoll = m_rateYaw = 0;
    m_stunned = 0;
    m_impact = 0;
    m_phase = Phase::Done;
}

DronePose Drone::cameraPose() const {
    DronePose camera = m_pose;
    const Vec3 right = m_pose.right();
    camera.fwd = rotate(m_pose.fwd, right, cameraTilt * kDegrees);
    camera.up = rotate(m_pose.up, right, cameraTilt * kDegrees);
    return camera;
}

float Drone::control() const { return 1 - std::min(1.0f, m_stunned / kRegain); }

// Acceleration given by the air, without the thrust
Vec3 Drone::airResistance() const {
    const Vec3 through = m_vel - air.wind; // the props and the drag only know the air
    const float climb = dot(through, m_pose.up);
    // Less drag for the same thrust: every top speed scales, hovering and handling stay the same. Faster than
    // the real drone, that only holds while it pushes ahead: once let go, the air slows it like the real one.
    const float moving = length(through);
    float share = speed;
    if (speed > 1 && !m_frame->assisted) {
        const float push = std::clamp(climb / std::max(moving, 0.1f) * 3, 0.0f, 1.0f) * std::min(1.0f, m_motors / hoverPower(*m_frame));
        share = 1 + (speed - 1) * push;
    }
    const float airspeed = moving / (share * share);
    return (through - m_pose.up * climb) * -(m_frame->dragSide * airspeed + m_frame->rotorDrag / share) - m_pose.up * (climb * m_frame->dragTop * airspeed);
}

// Acceleration at full power, along its up axis. Air already moving through the props leaves less to push.
float Drone::thrustPerPower() const {
    const float climb = dot(m_vel - air.wind, m_pose.up);
    return m_frame->thrustToWeight * kGravity * std::clamp(1 - climb / (m_frame->pitchSpeed * speed), 0.0f, 1.3f) * (1 - kRainThrustLoss * air.rain);
}

void Drone::integrate(const Sticks& in, float dt) {
    const Vec3 right = m_pose.right();
    float throttle = realThrottle ? (1 + in.throttle) / 2 : throttleCurve(in.throttle, hoverPower(*m_frame));
    float pitch, roll, yaw;
    if (mode == FlightMode::Acro && !m_frame->assisted) {
        const float fastest = maxRate * m_frame->agility * kDegrees;
        pitch = -rateCurve(in.pitch, kCenterRate, fastest);
        roll = rateCurve(in.roll, kCenterRate, fastest);
        yaw = rateCurve(in.yaw, kCenterRate, fastest * kYawShare);
    } else {
        const float pitchNow = std::asin(std::clamp(m_pose.fwd.y, -1.0f, 1.0f));
        const float rollNow = std::atan2(-right.y, m_pose.up.y);
        const auto level = [&](float target, float now) {
            const float fastest = kMaxLevelRate * std::min(1.0f, m_frame->agility);
            return std::clamp((target - now) * kLevelGain, -fastest, fastest);
        };
        float pitchWanted = -in.pitch * maxTilt * kDegrees, rollWanted = in.roll * maxTilt * kDegrees;
        if (m_frame->assisted) { // the sticks ask for a speed, it finds the tilt and the power
            const Vec3 ahead = normalize({ m_pose.fwd.x, 0, m_pose.fwd.z }, { 0, 0, -1 }), side = cross(ahead, { 0, 1, 0 });
            const Vec3 asked = (ahead * in.pitch + side * in.roll) * (m_frame->topSpeed * speed / std::max(1.0f, std::hypot(in.pitch, in.roll)));
            const Vec3 resistance = airResistance();
            const float rise = (in.throttle > 0 ? m_frame->climb : m_frame->descent) * in.throttle * speed + air.lift * 0.7f;
            const float lift = kGravity + (rise - m_vel.y) * kAssistedClimb - resistance.y;
            Vec3 lean = (Vec3{ asked.x - m_vel.x, 0, asked.z - m_vel.z } * kAssistedBrake - resistance) * (1 / std::max(lift, 0.5f * kGravity));
            lean.y = 0;
            lean = lean * std::min(1.0f, std::tan(kAssistedTilt) / std::max(length(lean), 1e-4f));
            pitchWanted = -std::atan(dot(lean, ahead));
            rollWanted = std::atan(dot(lean, side));
            throttle = std::sqrt(std::clamp(lift / (std::max(0.4f, m_pose.up.y) * std::max(1.0f, thrustPerPower())), 0.0f, 1.0f));
        } else {
            throttle = std::min(1.0f, throttle / std::sqrt(std::clamp(m_pose.up.y, 0.34f, 1.0f)));
        }
        // Heading turns around the vertical, whatever the tilt.
        const float heading = in.yaw * (m_frame->assisted ? kAssistedYawRate : kAngleYawRate * std::min(1.0f, m_frame->agility));
        pitch = level(pitchWanted, pitchNow) - heading * right.y;
        roll = level(rollWanted, rollNow) - heading * m_pose.fwd.y;
        yaw = heading * m_pose.up.y;
    }
    m_stunned = std::max(0.0f, m_stunned - dt);
    float follow = std::min(1.0f, dt / (m_stunned > 0 ? kStunnedRateLag : kRateLag));
    if (realistic) {
        const float control = this->control();
        pitch *= control;
        roll *= control;
        yaw *= control;
        throttle *= 1 - kLostPower * (1 - control);
        follow = std::min(1.0f, dt * (control / kRateLag + (1 - control) / kTumbleLag));
    }
    m_ratePitch += (pitch + air.twist.x * m_frame->gusts - m_ratePitch) * follow;
    m_rateRoll += (roll + air.twist.y * m_frame->gusts - m_rateRoll) * follow;
    m_rateYaw += (yaw + air.twist.z * m_frame->gusts - m_rateYaw) * follow;
    const Vec3 spin = this->spin();
    const float turning = length(spin);
    if (turning > 1e-6f) {
        const Vec3 axis = spin * (1 / turning);
        m_pose.fwd = rotate(m_pose.fwd, axis, turning * dt);
        m_pose.up = rotate(m_pose.up, axis, turning * dt);
    }
    // Stop rounding errors from skewing the axes over time.
    m_pose.fwd = normalize(m_pose.fwd, { 0, 0, -1 });
    m_pose.up = normalize(m_pose.up - m_pose.fwd * dot(m_pose.up, m_pose.fwd));

    m_motors += (std::max(throttle, kIdle) - m_motors) * std::min(1.0f, dt / m_frame->motorLag);
    const Vec3 acceleration = m_pose.up * (thrustPerPower() * m_motors * m_motors) + airResistance() - Vec3{ 0, kGravity + kRainPush * air.rain, 0 };
    m_vel = m_vel + acceleration * dt;
}

bool Drone::letPilotFly(const Sticks& sticks, float dt) {
    Motion motion{ m_pose.fwd, m_pose.up, m_vel, spin(), m_motors };
    if (!pilot || m_frame->assisted || m_stunned > 0 || dt <= 0 || !pilot->step(*this, sticks, dt, motion)) {
        return false;
    }
    m_pose.fwd = motion.fwd;
    m_pose.up = motion.up;
    m_vel = motion.vel - Vec3{ 0, kRainPush * air.rain * dt, 0 };
    m_motors = motion.motors;
    setSpin(motion.spin, 1e6f);
    return true;
}

void Drone::prepare(const Sticks& sticks, float dt) {
    if (pilot && !m_frame->assisted && m_stunned <= 0 && dt > 0) pilot->prepare(*this, sticks, dt, { m_pose.fwd, m_pose.up, m_vel - m_surge, spin(), m_motors });
}

void Drone::beginStep(const Sticks& sticks, float dt) {
    m_impact = 0;
    const int steps = std::max(1, static_cast<int>(std::ceil(dt / kSubstep)));
    const Vec3 before = m_vel;
    m_vel = m_vel - m_surge;
    m_piloted = letPilotFly(sticks, dt);
    for (int i = 0; i < steps && !m_piloted; ++i) {
        integrate(sticks, dt / steps);
    }
    m_surge = length(m_surge) > 0.5f ? m_surge * std::exp(-dt / kSurgeTime) : Vec3{};
    m_vel = m_vel + m_surge;
    if (!isFinite(m_vel) || !isFinite(m_pose.fwd) || !isFinite(m_pose.up)) {
        m_pose.fwd = { 0, 0, -1 };
        recover();
    }
    // Average over the step, so the path doesn't depend on the frame rate.
    const Vec3 after = m_vel;
    m_timeLeft = dt;
    m_iterations = 0;
    m_vel = (before + after) * 0.5f;
    const Vec3 gained = after - m_vel;
    startSweep();
    m_vel = m_vel + gained;
}

Vec3 Drone::sweepOffset(int index) const {
    const float spread = m_frame->radius * kSweepSpread;
    switch (index) {
        case 1: return m_u * spread;
        case 2: return m_u * -spread;
        case 3: return m_v * spread;
        case 4: return m_v * -spread;
        default: return {};
    }
}

void Drone::startSweep() {
    m_index = 0;
    m_len = length(m_vel) * m_timeLeft;
    if (m_len < 1e-5f || m_iterations >= kMaxIterations) {
        m_phase = Phase::Probe;
        return;
    }
    ++m_iterations;
    m_dir = normalize(m_vel);
    m_u = normalize(cross(m_dir, std::fabs(m_dir.y) < 0.9f ? Vec3{ 0, 1, 0 } : Vec3{ 1, 0, 0 }));
    m_v = cross(m_dir, m_u);
    m_travel = m_len;
    m_touched = false;
    m_phase = Phase::Sweep;
}

bool Drone::nextRay(Ray& out) const {
    switch (m_phase) {
        case Phase::Sweep:
            out = { m_pose.pos + sweepOffset(m_index), m_dir * (m_len + m_frame->radius) };
            return true;
        case Phase::NormalU:
        case Phase::NormalV:
            out = { m_origin + (m_phase == Phase::NormalU ? m_u : m_v) * kNormalOffset, m_dir * (length(m_contact - m_origin) + 1.0f) };
            return true;
        case Phase::Probe:
            out = { m_pose.pos, kProbeAxes[m_index] * m_frame->radius };
            return true;
        case Phase::Done:
            break;
    }
    return false;
}

void Drone::rayResult(bool hit, Vec3 hitPos) {
    hit = hit && isFinite(hitPos);
    switch (m_phase) {
        case Phase::Sweep:
            if (hit) {
                // How far the front of the sphere can go along this ray.
                const Vec3 origin = m_pose.pos + sweepOffset(m_index);
                const float front = m_index == 0 ? m_frame->radius : m_frame->radius * std::sqrt(1 - kSweepSpread * kSweepSpread);
                const float travel = length(hitPos - origin) - front;
                if (travel < m_travel) {
                    m_travel = travel;
                    m_touched = true;
                    m_origin = origin;
                    m_contact = hitPos;
                }
            }
            if (++m_index == kSweepRays) {
                endSweep();
            }
            break;
        case Phase::NormalU:
            // Without a second and third point on the same surface, treat it as a wall facing us.
            if (!hit || length(hitPos - m_contact) > 1.0f) {
                resolveSweep(-m_dir);
                break;
            }
            m_contactU = hitPos;
            m_phase = Phase::NormalV;
            break;
        case Phase::NormalV: {
            Vec3 normal = -m_dir;
            if (hit && length(hitPos - m_contact) <= 1.0f) {
                normal = normalize(cross(m_contactU - m_contact, hitPos - m_contact), -m_dir);
                if (dot(normal, m_dir) > 0) {
                    normal = -normal;
                }
            }
            resolveSweep(normal);
            break;
        }
        case Phase::Probe:
            if (hit) {
                const Vec3 axis = kProbeAxes[m_index];
                const float depth = m_frame->radius - length(hitPos - m_pose.pos);
                if (depth > 0) {
                    m_pose.pos = m_pose.pos - axis * depth;
                    applyContact(-axis, false);
                }
            }
            if (++m_index == 6) {
                m_phase = Phase::Done;
            }
            break;
        case Phase::Done:
            break;
    }
}

void Drone::endSweep() {
    if (m_touched) {
        m_phase = Phase::NormalU;
        return;
    }
    m_pose.pos = m_pose.pos + m_dir * m_len;
    m_phase = Phase::Probe;
    m_index = 0;
}

void Drone::resolveSweep(Vec3 normal) {
    // Travel until the sphere touches the plane that was hit, but never past what the rays allow.
    const float facing = std::max(0.05f, -dot(m_dir, normal));
    const float toPlane = (dot(m_pose.pos - m_contact, normal) - m_frame->radius) / facing;
    const float travel = std::clamp(std::min(toPlane, m_travel + m_frame->radius), 0.0f, m_len);
    m_pose.pos = m_pose.pos + m_dir * travel;
    applyContact(normal, true);

    // Continue with the time that is left, bouncing or sliding.
    m_timeLeft *= 1 - travel / m_len;
    startSweep();
}

Vec3 Drone::spin() const {
    return m_pose.right() * m_ratePitch + m_pose.fwd * m_rateRoll - m_pose.up * m_rateYaw;
}

void Drone::setSpin(Vec3 spin, float fastest) {
    const float amount = length(spin);
    if (amount > fastest) {
        spin = spin * (fastest / amount);
    }
    m_ratePitch = dot(spin, m_pose.right());
    m_rateRoll = dot(spin, m_pose.fwd);
    m_rateYaw = -dot(spin, m_pose.up);
}

// A rigid body touching with the propeller that sticks out the most towards the obstacle.
void Drone::crash(Vec3 normal, bool bounce) {
    const float into = -dot(m_vel, normal);
    const float size = m_frame->radius / 0.2f, inertia = kInertia * size * size;
    const auto side = [&](Vec3 axis, float arm) { return axis * (std::clamp(dot(axis, normal) * -6, -1.0f, 1.0f) * arm * size); };
    const Vec3 at = side(m_pose.right(), kArmX) + side(m_pose.fwd, kArmX) + side(m_pose.up, kArmY);
    const Vec3 spinning = spin();
    const Vec3 touch = m_vel + cross(spinning, at); // speed of the point that touches
    const float touchInto = std::max(0.0f, -dot(touch, normal));
    const auto resistance = [&](Vec3 direction) {
        const Vec3 lever = cross(at, direction);
        return 1 + dot(lever, lever) / inertia;
    };
    const float push = touchInto * (1 + (bounce && into > kBounceSpeed ? kCrashBounce : 0.0f)) / resistance(normal);
    Vec3 impulse = normal * push;
    const Vec3 along = touch - normal * dot(touch, normal);
    if (const float sliding = length(along); sliding > 1e-4f) {
        const Vec3 way = along * (1 / sliding);
        impulse = impulse - way * std::min(kCrashFriction * push, sliding / resistance(way));
    }
    m_vel = m_vel + impulse;
    m_vel = m_vel + normal * std::max(0.0f, -dot(m_vel, normal)); // the centre can never go in
    setSpin(spinning + cross(at, impulse) * (1 / inertia), std::max(kCrashSpin, length(spinning)));
    if (into > kCrashSpeed) {
        const float severity = std::min(1.0f, (into - kCrashSpeed) / (kWorstCrash - kCrashSpeed));
        m_stunned = std::max(m_stunned, 0.25f + 1.35f * severity);
    }
}

void Drone::strike(Vec3 push, Vec3 at) {
    if (!isFinite(push) || !isFinite(at)) {
        return;
    }
    push = push * std::clamp(std::sqrt(0.65f / m_frame->mass), 0.8f, 1.7f); // a lighter one goes further
    m_vel = m_vel * 0.3f + push;
    m_surge = m_surge * 0.3f;
    // Never hit exactly in the middle: it always spins a bit.
    const Vec3 lever = at + m_pose.up * 0.05f;
    const Vec3 arm = lever * std::min(1.0f, 0.13f / std::max(length(lever), 1e-4f));
    setSpin(spin() + cross(arm, push) * (1 / kInertia), kStrikeSpin);
    m_stunned = std::max(m_stunned, 0.9f + 0.9f * std::min(1.0f, length(push) / 20));
}

void Drone::bolt(float boost) {
    const Vec3 ahead = normalize({ m_pose.fwd.x, 0, m_pose.fwd.z }, { 0, 0, -1 });
    // What it had sideways or backwards is lost.
    m_surge = ahead * boost + Vec3{ 0, std::min(boost * 0.08f, 8.0f), 0 };
    m_vel = ahead * std::max(0.0f, dot(m_vel, ahead)) + Vec3{ 0, std::clamp(m_vel.y, -5.0f, 5.0f), 0 } + m_surge;
    m_motors = 1;
    m_rateRoll += 7; // it shakes the frame, but the flight controller copes
    m_ratePitch -= 2;
}

void Drone::applyContact(Vec3 normal, bool bounce) {
    const float into = -dot(m_vel, normal);
    if (into <= 0) {
        return;
    }
    m_impact = std::max(m_impact, into);
    m_surge = (m_surge + normal * std::max(0.0f, -dot(m_surge, normal))) * (into > kCrashSpeed ? 0.3f : 1.0f);
    if (realistic) {
        crash(normal, bounce);
        return;
    }
    const bool hard = into > kBounceSpeed;
    const float push = into * (1 + (bounce && hard ? kBounce : 0.0f));
    const Vec3 along = m_vel + normal * into;
    const float sliding = length(along);
    const Vec3 friction = sliding > 1e-4f ? along * (-std::min(1.0f, kFriction * push / sliding)) : Vec3{};
    const Vec3 impulse = normal * push + friction;
    m_vel = m_vel + impulse;

    if (hard) {
        // It lands on the arm that sticks out the most towards the obstacle, which spins it.
        const Vec3 right = m_pose.right();
        const Vec3 arm = right * (dot(right, normal) > 0 ? -kArm : kArm) + m_pose.fwd * (dot(m_pose.fwd, normal) > 0 ? -kArm : kArm);
        Vec3 spin = cross(arm, impulse) * kSpinPerImpulse;
        const float amount = length(spin);
        if (amount > kMaxImpactSpin) {
            spin = spin * (kMaxImpactSpin / amount);
        }
        m_ratePitch += dot(spin, right);
        m_rateRoll += dot(spin, m_pose.fwd);
        m_rateYaw -= dot(spin, m_pose.up);
        m_stunned = std::max(m_stunned, std::min(0.4f, into * 0.02f));
    }
}

bool Drone::keepInside(const FlightArea& area) {
    const Vec3 inside = area.clamp(m_pose.pos);
    const bool heldX = inside.x != m_pose.pos.x;
    const bool heldZ = inside.z != m_pose.pos.z;
    if (heldX) m_vel.x = m_surge.x = 0;
    if (heldZ) m_vel.z = m_surge.z = 0;
    m_pose.pos = inside;
    return heldX || heldZ;
}
