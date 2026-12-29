#pragma once

#include "mealkit/core/DetMath.h"
#include "mealkit/core/Reflect.h"
#include "mealkit/physics/PhysicsWorld.h"
#include "mealkit/sim/Ragdoll.h"

#include <algorithm>
#include <cmath>

// Character movement modes (docs/CODING_MODEL.md "Character movement"). Not inheritance: each Pawn kind picks a mode + MoveTuning.
// Input/AI → MoveIntent → move() (per mode) → physics step → senseMover() (position, velocity, grounded).
// Mover is simulation state (a field of the game's Pawn, so it's hashed and snapshotted); the physics-side state is in PhysicsWorld.
//   Kinematic: Jolt CharacterVirtual. Precise control, stairs, slopes, moving platforms. Pushes boxes, isn't pushed back by them.
//   Capsule:   rigid capsule with locked rotation, velocity steered toward the wish. Shoving party games; stairs/slopes feel awkward.
//   Floating:  rigid capsule hovering on a spring over a downward ray. Physics interaction + smooth over bumps and small steps.
//   Ragdoll:   active ragdoll (sim/Ragdoll.h). The pelvis hovers and steers like Floating and is turned upright toward the move
//              direction; the other parts are motorized toward a gait pose. knockRagdoll() makes it limp for a while (slapstick).
// Call move() for every Mover in a fixed order (Pawn id order) before PhysicsWorld::step, and senseMover() after it.
namespace mealkit::sim {

MEALKIT_ENUM(MoveMode, u8, Kinematic, Capsule, Floating, Ragdoll);

MEALKIT_STRUCT(MoveTuning) {
    MEALKIT_FIELD(f32, speed, 7.0f, "Speed (m/s)|group=Movement");
    MEALKIT_FIELD(f32, groundAccel, 12.0f, "Ground acceleration (1/s)");
    MEALKIT_FIELD(f32, airAccel, 3.0f, "Air acceleration (1/s)");
    MEALKIT_FIELD(f32, jumpSpeed, 8.0f, "Jump speed (m/s)|group=Jump and ground");
    MEALKIT_FIELD(f32, jumpMaxRise, 1.0f, "No jump while rising faster than this (m/s)");
    MEALKIT_FIELD(f32, groundProbe, 0.12f, "Ground detection margin (m)");
    MEALKIT_FIELD(f32, maxSlope, 50.0f, "Kinematic/Floating: steepest walkable slope (degrees)|group=Kinematic");
    MEALKIT_FIELD(f32, stepUp, 0.4f, "Kinematic: step height (m)");
    MEALKIT_FIELD(f32, stickDown, 0.5f, "Kinematic: snap to floor below (m)");
    MEALKIT_FIELD(f32, floatHeight, 0.3f, "Floating: hover gap under the capsule (m)|group=Floating");
    MEALKIT_FIELD(f32, floatSpring, 300.0f, "Floating: spring (1/s²)");
    MEALKIT_FIELD(f32, floatDamping, 25.0f, "Floating: damping (1/s)");
    MEALKIT_FIELD(f32, ragdollHover, 0.03f, "Ragdoll: gap kept under the feet (m)|group=Ragdoll");
    MEALKIT_FIELD(f32, ragdollTorque, 600.0f, "Ragdoll: motor torque (N·m, the chest gets about this much)");
    MEALKIT_FIELD(f32, ragdollLimp, 0.03f, "Ragdoll: motor torque while knocked down (fraction)");
    MEALKIT_FIELD(f32, ragdollFrequency, 8.0f, "Ragdoll: motor stiffness (Hz)");
    MEALKIT_FIELD(f32, ragdollUpright, 10.0f, "Ragdoll: turning upright and toward the move direction (1/s)");
    MEALKIT_FIELD(f32, ragdollStride, 0.6f, "Ragdoll: leg swing (radians)");
    MEALKIT_FIELD(f32, ragdollCadence, 4.0f, "Ragdoll: gait phase per meter walked (radians/m)");
};

// Wading and swimming (sim/Water.h). A game that tunes them puts a SwimTuning field in its own tuning and passes it to move(). The levels are
// parts of the character's height under water, so they fit any size. Wading works in every mode, swimming and diving in Kinematic and Ragdoll.
MEALKIT_STRUCT(SwimTuning) {
    MEALKIT_FIELD(f32, wadeFrom, 0.2f, "Wading from (part of the height under water)|group=Wading");
    MEALKIT_FIELD(f32, wadeSpeed, 0.7f, "Wading speed factor");
    MEALKIT_FIELD(f32, swimFrom, 0.65f, "Swimming from (part of the height under water)|group=Swimming");
    MEALKIT_FIELD(f32, floatAt, 0.75f, "Floating level (part of the height under water, above the swimming level)");
    MEALKIT_FIELD(f32, speed, 0.6f, "Swimming speed factor");
    MEALKIT_FIELD(f32, accel, 4.0f, "Swimming acceleration (1/s)");
    MEALKIT_FIELD(f32, spring, 30.0f, "Pull to the floating level (1/s²)");
    MEALKIT_FIELD(f32, damping, 6.0f, "Vertical water damping (1/s)");
    MEALKIT_FIELD(f32, diveSpeed, 3.0f, "Speed down and up while diving (m/s)");
    MEALKIT_FIELD(f32, ragdollKick, 5.0f, "Ragdoll: swimming strokes (radians/s)");
    MEALKIT_FIELD(f32, ragdollLean, 60.0f, "Ragdoll: leans forward while swimming at full speed (degrees)");
};

// What a character wants to do this tick (humans from input, AI from decisions). Not state.
struct MoveIntent {
    Vec3 wish; // horizontal move direction, length 0..1 (longer is clamped)
    bool jump = false;
    f32 dive = 0.0f; // swimmers: 1 = down, -1 = up at SwimTuning::diveSpeed. 0 = the water lifts the character back to the surface
    // Driven: this tick's velocity is given instead of steered toward wish (a clip's root motion, asset/RootMotion.h). The mover still collides,
    // climbs steps and falls; wish only turns a Ragdoll, jump is ignored. A knocked down Ragdoll isn't driven
    bool driven = false;
    bool driveVertical = false; // drive.y too, instead of gravity, buoyancy and the hover spring (exact in Kinematic, close in the others)
    Vec3 drive;                 // m/s, world space
    // On a moving platform (standsOn): movement is meant relative to it, so the character is carried along and jumps with it
    bool rides = false;
    Vec3 ride; // the platform's velocity (m/s, world space)
};

struct MoverShape {
    Vec3 position;        // capsule center
    f32 halfHeight = 0.9f; // half of the whole height
    f32 radius = 0.45f;
    f32 mass = 80.0f;
    u32 group = 0; // Ragdoll: nonzero collision group unique to this character (its parts ignore each other)
};

MEALKIT_STRUCT(Mover) {
    MEALKIT_FIELD(MoveMode, mode, MoveMode::Kinematic, "Mode");
    MEALKIT_FIELD(physics::BodyId, body, physics::kInvalidBody, "Body (Kinematic: the body following the character)");
    MEALKIT_FIELD(physics::CharacterId, character, physics::kInvalidCharacter, "Character (Kinematic)");
    MEALKIT_FIELD(f32, halfHeight, 0.0f, "Half height (m)");
    MEALKIT_FIELD(u32, grounded, 0, "Grounded");
    MEALKIT_FIELD(f32, groundGap, 0.0f, "Floating/Ragdoll: distance from the capsule bottom to the ground (m, -1 if none in reach)");
    MEALKIT_FIELD(Vec3, groundNormal, (Vec3{0.0f, 1.0f, 0.0f}), "Floating: normal of the ground under the capsule");
    MEALKIT_FIELD(Ragdoll, ragdoll, {}, "Ragdoll: parts and joints");
};

inline Mover createMover(physics::PhysicsWorld& world, MoveMode mode, const MoverShape& shape, const MoveTuning& t) {
    Mover m;
    m.mode = mode;
    m.halfHeight = shape.halfHeight;
    const f32 cylinder = std::max(shape.halfHeight - shape.radius, 0.01f);
    if (mode == MoveMode::Kinematic) {
        physics::CharacterDesc d;
        d.position = shape.position;
        d.halfHeight = cylinder;
        d.radius = shape.radius;
        d.mass = shape.mass;
        d.maxSlopeCos = detCos(t.maxSlope * (kDetPi / 180.0f)); // const-ok: degrees → radians
        m.character = world.createCharacter(d);
        m.body = world.characterBody(m.character);
        return m;
    }
    if (mode == MoveMode::Ragdoll) {
        const Vec3 feet = shape.position - Vec3{0.0f, shape.halfHeight, 0.0f};
        m.ragdoll = createRagdoll(world, feet, shape.halfHeight * 2.0f, shape.mass, shape.group, t.ragdollTorque,
                                  t.ragdollFrequency);
        m.body = m.ragdoll.parts[0]; // the pelvis
        return m;
    }
    physics::BodyDesc d;
    d.position = shape.position;
    d.lockRotation = true;
    d.friction = 0.0f;
    d.restitution = 0.0f;
    d.linearDamping = 0.0f;
    d.mass = shape.mass;
    d.allowSleep = false;
    m.body = world.createCapsule(cylinder, shape.radius, d);
    return m;
}

inline void destroyMover(physics::PhysicsWorld& world, Mover& m) {
    if (m.mode == MoveMode::Ragdoll) destroyRagdoll(world, m.ragdoll);
    else if (m.character != physics::kInvalidCharacter) world.destroyCharacter(m.character); // also its body
    else if (m.body != physics::kInvalidBody) world.destroy(m.body);
    m.character = physics::kInvalidCharacter;
    m.body = physics::kInvalidBody;
}

inline Vec3 moverVelocity(const physics::PhysicsWorld& world, const Mover& m) {
    return m.mode == MoveMode::Kinematic ? world.characterVelocity(m.character) : world.linearVelocity(m.body);
}

// Ragdoll: the whole body gets the pelvis's velocity change (limbs come along)
inline void addRagdollVelocity(physics::PhysicsWorld& world, const Ragdoll& r, Vec3 delta) {
    for (u32 i = 0; i < kRagdollParts; ++i) world.addLinearVelocity(r.parts[i], delta);
}

inline void setMoverVelocity(physics::PhysicsWorld& world, const Mover& m, Vec3 v) {
    if (m.mode == MoveMode::Kinematic) world.setCharacterVelocity(m.character, v);
    else if (m.mode == MoveMode::Ragdoll) addRagdollVelocity(world, m.ragdoll, v - world.linearVelocity(m.body));
    else world.setLinearVelocity(m.body, v);
}

// Ragdoll: goes limp for ticks (motors weak, no balance or hovering) and gets a velocity change. Other modes just get the velocity
inline void knockRagdoll(physics::PhysicsWorld& world, Mover& m, u32 ticks, Vec3 delta) {
    if (m.mode != MoveMode::Ragdoll) {
        setMoverVelocity(world, m, moverVelocity(world, m) + delta);
        return;
    }
    m.ragdoll.limpTicks = ticks > m.ragdoll.limpTicks ? ticks : m.ragdoll.limpTicks;
    addRagdollVelocity(world, m.ragdoll, delta);
}

// Ragdoll pelvis: angular velocity that turns it upright and toward yaw (arithmetic only: quaternion error × rate). lean: forward (radians)
inline Vec3 ragdollUprightVelocity(Quat pelvis, Vec3 wish, f32 rate, f32 lean = 0.0f) {
    f32 yaw;
    if (lengthSq(wish) > 1e-4f) yaw = detAtan2(wish.x, wish.z); // const-ok: no direction below this
    else {
        const Vec3 forward = rotate(pelvis, {0.0f, 0.0f, 1.0f});
        yaw = detAtan2(forward.x, forward.z);
    }
    Quat goal = detYawQuat(yaw);
    if (lean != 0.0f) goal = goal * detQuatFromAxisAngle({1.0f, 0.0f, 0.0f}, lean);
    Quat error = goal * Quat{-pelvis.x, -pelvis.y, -pelvis.z, pelvis.w};
    if (error.w < 0.0f) error = {-error.x, -error.y, -error.z, -error.w};
    return Vec3{error.x, error.y, error.z} * (2.0f * rate);
}


// Whether the character stands on one of the game's moving platforms (kinematic bodies the game gives a velocity each tick); then
// `velocity` is that body's. Set the platforms' velocities first, then pass the answer to move() as intent.rides and intent.ride.
inline bool standsOn(const physics::PhysicsWorld& world, const Mover& m, const MoveTuning& t, const physics::BodyId* platforms, u32 count, Vec3& velocity) {
    const bool kinematic = m.mode == MoveMode::Kinematic, ragdoll = m.mode == MoveMode::Ragdoll;
    const bool hovers = ragdoll || m.mode == MoveMode::Floating; // held up by a spring, which reaches further than `grounded`
    if (count == 0 || !(hovers ? m.groundGap > -1.0f : m.grounded != 0)) return false;
    const Vec3 from = kinematic ? world.characterPosition(m.character) : world.position(m.body);
    // As far down as senseMover looks for the ground
    const f32 reach = ragdoll ? ragdollPelvisHeight(m.ragdoll) + t.groundProbe + t.ragdollHover * 2.0f + m.halfHeight * 0.5f
                              : m.halfHeight + t.groundProbe + (m.mode == MoveMode::Floating ? t.floatHeight * 2.0f : 0.0f);
    physics::RayHit hit;
    const physics::BodyId self = kinematic ? world.characterBody(m.character) : m.body;
    if (!(ragdoll ? world.castRay(from, {0.0f, -reach, 0.0f}, hit, self, m.ragdoll.group) : world.castRay(from, {0.0f, -reach, 0.0f}, hit, self))) return false;
    for (u32 i = 0; i < count; ++i) {
        if (platforms[i] != hit.body) continue;
        velocity = world.linearVelocity(hit.body);
        return true;
    }
    return false;
}

// Whether a character with this much water above its feet swims (also for views: it isn't stored state)
inline bool swimming(const Mover& m, f32 waterDepth, const SwimTuning& swim = SwimTuning{}) {
    return (m.mode == MoveMode::Kinematic || m.mode == MoveMode::Ragdoll) && waterDepth > 0.0f && waterDepth >= swim.swimFrom * m.halfHeight * 2.0f;
}
// Whether the water is over its head: a game counts the air from here (a TickTimer), and the view muffles its sound
inline bool underwater(const Mover& m, f32 waterDepth) { return waterDepth > m.halfHeight * 2.0f; }

// Applies this tick's intent. Returns true when it jumped (for view notifications).
// waterDepth: meters of water above the feet (sim::waterDepth, sim/Water.h), 0 when dry. A swimmer floats and can jump out from the surface.
// flow: the current there (sim::waterFlow): swimmers go with it, waders by the part of their height under water.
inline bool move(physics::PhysicsWorld& world, Mover& m, const MoveIntent& intent, const MoveTuning& t, f32 speedScale,
                 Vec3 gravity, f32 dt, f32 waterDepth = 0.0f, const SwimTuning& swim = SwimTuning{}, Vec3 flow = {}) {
    Vec3 wish = intent.wish;
    const f32 wishLen2 = lengthSq(wish);
    if (wishLen2 > 1.0f) wish = wish / std::sqrt(wishLen2);
    const f32 height = m.halfHeight * 2.0f;
    const bool swims = swimming(m, waterDepth, swim);
    const bool wades = !swims && waterDepth > 0.0f && waterDepth >= swim.wadeFrom * height;
    const f32 speed = t.speed * speedScale * (swims ? swim.speed : wades ? swim.wadeSpeed : 1.0f);

    Vec3 v = moverVelocity(world, m);
    const bool rides = intent.rides && !swims; // without it everything below computes exactly what it did before
    if (rides) v = v - intent.ride;
    const f32 accel = std::min(1.0f, (swims ? swim.accel : m.grounded ? t.groundAccel : t.airAccel) * dt);
    Vec3 target = wish * speed;
    if ((swims || wades) && (flow.x != 0.0f || flow.z != 0.0f)) { // only then: still water computes exactly what it did before
        const f32 drift = swims ? 1.0f : std::min(1.0f, waterDepth / height);
        target.x += flow.x * drift;
        target.z += flow.z * drift;
    }
    if (intent.driven) {
        v.x = intent.drive.x;
        v.z = intent.drive.z;
    } else {
        v.x += (target.x - v.x) * accel;
        v.z += (target.z - v.z) * accel;
    }
    const f32 rise = v.y; // relative to the platform
    if (rides) v = v + intent.ride;
    const bool lifted = intent.driven && intent.driveVertical;
    // Swimmers jump from the surface only, floor or not
    const bool canJump = swims ? waterDepth <= swim.floatAt * height + t.groundProbe : m.grounded != 0;
    const bool jumped = canJump && intent.jump && !intent.driven && rise < t.jumpMaxRise;
    const f32 lift = rides ? intent.ride.y : 0.0f;
    const f32 jumpSpeed = rides && lift > 0.0f ? t.jumpSpeed + lift : t.jumpSpeed;
    // Stays on a platform that slows down, stops or sinks, unless it just jumped off
    const bool sticks = rides && !jumped && !lifted && rise < t.jumpSpeed * 0.5f; // const-ok: half a jump is a jump

    // Swimmers: the water carries the weight. A dive moves up or down at its own speed, otherwise a damped pull to the floating level, at most as
    // strong as gravity. Going up ends at the surface
    const auto swimRise = [&](f32 rising) {
        const f32 above = waterDepth - swim.floatAt * height; // how far below the floating level
        const f32 dive = std::clamp(intent.dive, -1.0f, 1.0f);
        if (dive > 0.0f || (dive < 0.0f && above > swim.diveSpeed * dt * 2.0f)) return rising + ((dive > 0.0f && m.grounded ? 0.0f : -dive * swim.diveSpeed) - rising) * accel; // the bed ends a dive
        const f32 limit = std::abs(gravity.y);
        rising -= rising * std::min(1.0f, swim.damping * dt);
        return rising + std::clamp(above * swim.spring, -limit, limit) * dt;
    };

    switch (m.mode) {
    case MoveMode::Kinematic: {
        if (lifted) {
            v.y = intent.drive.y;
        } else if (swims) {
            v.y = swimRise(v.y);
        } else {
            // Not a rigid body: gravity is ours. On the ground, ride along with what's underfoot.
            const physics::CharacterGround ground = world.characterGround(m.character);
            if (ground.supported && v.y <= ground.velocity.y) v.y = ground.velocity.y;
            else v = v + gravity * dt;
        }
        if (sticks) v.y = lift;
        if (jumped) v.y = jumpSpeed;
        world.moveCharacter(m.character, v, gravity, dt, t.stepUp, swims || (lifted && v.y > 0.0f) ? 0.0f : t.stickDown); // swimmers don't snap to the bed
        break;
    }
    case MoveMode::Capsule:
        if (jumped) v.y = jumpSpeed;
        else if (lifted) v.y = intent.drive.y - gravity.y * dt; // the step takes gravity off again
        else if (sticks) v.y = lift;
        world.setLinearVelocity(m.body, v);
        break;
    case MoveMode::Floating:
        // Steeper than maxSlope underfoot (senseMover gave no ground): no spring, gravity slides it down, and the part of the move that
        // goes into the slope is dropped, so a cliff is a wall and not a slow climb
        if (m.groundNormal.y < detCos(t.maxSlope * (kDetPi / 180.0f))) { // const-ok: degrees → radians
            const f32 h = std::sqrt(m.groundNormal.x * m.groundNormal.x + m.groundNormal.z * m.groundNormal.z);
            if (h > 0.0f) {
                const f32 nx = m.groundNormal.x / h, nz = m.groundNormal.z / h;
                const f32 into = v.x * nx + v.z * nz;
                if (into < 0.0f) {
                    v.x -= into * nx;
                    v.z -= into * nz;
                }
            }
        }
        if (jumped) v.y = jumpSpeed;
        else if (lifted) v.y = intent.drive.y - gravity.y * dt; // the step takes gravity off again
        else if (m.groundGap >= 0.0f) // ground within reach: spring toward the hover gap, damped (cancels gravity at rest)
            v.y += ((t.floatHeight - m.groundGap) * t.floatSpring - (v.y - lift) * t.floatDamping - gravity.y) * dt;
        world.setLinearVelocity(m.body, v);
        break;
    case MoveMode::Ragdoll: {
        Ragdoll& r = m.ragdoll;
        if (r.limpTicks > 0) { // knocked down: physics only, no jumping. floatRagdoll (sim/Water.h) lets it float
            --r.limpTicks;
            driveRagdoll(world, r, RagdollPose{}, t.ragdollTorque * t.ragdollLimp);
            return false;
        }
        if (jumped) v.y = jumpSpeed;
        else if (lifted) v.y = intent.drive.y - gravity.y * dt; // the step takes gravity off again
        else if (swims) v.y = swimRise(v.y) - gravity.y * dt;
        else if (m.groundGap > -1.0f) // ground in reach (lying down too: the spring gets it back up)
            v.y += ((t.ragdollHover - m.groundGap) * t.floatSpring - (v.y - lift) * t.floatDamping - gravity.y) * dt;
        world.setLinearVelocity(m.body, v);
        // The rest of the body: weightless while held up (the pelvis spring carries it), and it jumps along
        const Vec3 limbs = jumped ? Vec3{0.0f, jumpSpeed, 0.0f} : swims || m.groundGap > -1.0f ? gravity * -dt : Vec3{};
        for (u32 i = 1; i < kRagdollParts; ++i) world.addLinearVelocity(r.parts[i], limbs);
        if (rides) // and rides along, or it would drag the pelvis off
            for (u32 i = 1; i < kRagdollParts; ++i) {
                const Vec3 behind = intent.ride - world.linearVelocity(r.parts[i]);
                world.addLinearVelocity(r.parts[i], Vec3{behind.x, 0.0f, behind.z} * accel);
            }
        if (swims) // the water carries every part with the pelvis, or the limbs would hold it back
            for (u32 i = 1; i < kRagdollParts; ++i) world.addLinearVelocity(r.parts[i], (v - world.linearVelocity(r.parts[i])) * 0.5f);
        if (swims) { // strokes all the time, wider while it moves, lying forward the faster it is
            const f32 through = std::sqrt((v.x - flow.x) * (v.x - flow.x) + (v.z - flow.z) * (v.z - flow.z));
            const f32 amount = speed > 0.0f ? std::min(1.0f, through / speed) : 0.0f;
            const f32 lean = swim.ragdollLean * amount * (kDetPi / 180.0f); // const-ok: degrees → radians
            world.setAngularVelocity(m.body, ragdollUprightVelocity(world.rotation(m.body), wish, t.ragdollUpright, lean));
            r.phase += swim.ragdollKick * (0.5f + 0.5f * amount) * dt;
            if (r.phase > kDetPi) r.phase -= 2.0f * kDetPi; // keep it in -pi..pi
            driveRagdoll(world, r, ragdollSwim(r.phase, amount), t.ragdollTorque);
            break;
        }
        world.setAngularVelocity(m.body, ragdollUprightVelocity(world.rotation(m.body), wish, t.ragdollUpright));
        const Vec3 along = rides ? v - intent.ride : v;
        const f32 moving = std::sqrt(along.x * along.x + along.z * along.z);
        r.phase += moving * dt * t.ragdollCadence;
        if (r.phase > kDetPi) r.phase -= 2.0f * kDetPi; // keep it in -pi..pi
        const f32 amount = m.grounded && speed > 0.0f ? std::min(1.0f, moving / speed) : 0.0f;
        driveRagdoll(world, r, ragdollGait(r.phase, amount, t.ragdollStride), t.ragdollTorque);
        break;
    }
    }
    return jumped;
}

// After the physics step: position, velocity, grounded
inline void senseMover(const physics::PhysicsWorld& world, Mover& m, const MoveTuning& t, Vec3& position, Vec3& velocity) {
    if (m.mode == MoveMode::Kinematic) {
        position = world.characterPosition(m.character);
        velocity = world.characterVelocity(m.character);
        m.grounded = world.characterGround(m.character).supported ? 1u : 0u;
        return;
    }
    if (m.mode == MoveMode::Ragdoll) { // position = the standing capsule center above the feet under the pelvis
        Ragdoll& r = m.ragdoll;
        senseRagdoll(world, r);
        const Vec3 pelvis = r.partPositions[0];
        const f32 lift = ragdollPelvisHeight(r);
        position = pelvis + Vec3{0.0f, m.halfHeight - lift, 0.0f};
        velocity = world.linearVelocity(m.body);
        const f32 reach = lift + t.groundProbe + t.ragdollHover * 2.0f + m.halfHeight * 0.5f; // also senses a fall early
        physics::RayHit hit;
        const bool hitGround = world.castRay(pelvis, {0.0f, -reach, 0.0f}, hit, m.body, r.group);
        m.groundGap = hitGround ? std::max(hit.fraction * reach - lift, -0.9f * lift) : -1.0f; // const-ok: lying stays above -1 (none)
        m.grounded = hitGround && r.limpTicks == 0 && m.groundGap <= t.ragdollHover + t.groundProbe ? 1u : 0u;
        return;
    }
    position = world.position(m.body);
    velocity = world.linearVelocity(m.body);
    // Floating looks further down: the spring holds it floatHeight above the ground
    const f32 reach = m.halfHeight + t.groundProbe + (m.mode == MoveMode::Floating ? t.floatHeight * 2.0f : 0.0f);
    physics::RayHit hit;
    const bool hitGround = world.castRay(position, {0.0f, -reach, 0.0f}, hit, m.body);
    // Floating: ground steeper than maxSlope doesn't hold the capsule up (move() slides it off)
    const bool steep = m.mode == MoveMode::Floating && hitGround && hit.normal.y < detCos(t.maxSlope * (kDetPi / 180.0f)); // const-ok: degrees → radians
    m.groundNormal = hitGround ? hit.normal : Vec3{0.0f, 1.0f, 0.0f};
    m.groundGap = hitGround && !steep ? hit.fraction * reach - m.halfHeight : -1.0f;
    m.grounded = hitGround && !steep && (m.mode != MoveMode::Floating || m.groundGap <= t.floatHeight + t.groundProbe) ? 1u : 0u;
}

} // namespace mealkit::sim
