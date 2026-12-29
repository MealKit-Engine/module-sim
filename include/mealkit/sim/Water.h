#pragma once

#include "mealkit/physics/PhysicsWorld.h"
#include "mealkit/sim/Movement.h"
#include "mealkit/scene/Scene.h"

#include <vector>

// Water in the simulation (docs/CODING_MODEL.md "Water"): the scene's `water` objects, each a box with a flat surface on top.
// The volumes come from the scene, so they are the same on every peer and aren't state: read them once when a match starts.
// The visible waves are view only and don't move the surface here.
//   Bodies:     applyWater() for each dynamic body before PhysicsWorld::step, in the game's body order (Pool slot order).
//   Characters: waterDepth() at the feet, passed to move() (sim/Movement.h: wading, swimming, diving), then floatRagdoll() for knocked down ones.
namespace mealkit::sim {

struct WaterVolume {
    Vec3 min, max; // max.y = the surface
    physics::BuoyancyDesc water;
};

inline constexpr f32 kWaterFloorSlack = 0.1f; // a point this far under a volume's floor still counts (feet resting on a pool bed)

// The water objects of a scene, in scene order (pass a flattened scene, as the game loads it)
inline std::vector<WaterVolume> readWaterVolumes(const scene::Scene& scene) {
    std::vector<WaterVolume> volumes;
    for (const scene::Entity& e : scene.entities) {
        if (!e.is(scene::kTypeWater)) continue;
        const scene::Bounds b = scene::areaBounds(e);
        const scene::WaterFields f = scene::readObject<scene::WaterFields>(e);
        WaterVolume v;
        v.min = b.min;
        v.max = b.max;
        v.water.buoyancy = f.buoyancy;
        v.water.linearDrag = f.linearDrag;
        v.water.angularDrag = f.angularDrag;
        v.water.flow = {f.flow.x, 0.0f, f.flow.z}; // a current runs along the surface
        volumes.push_back(v);
    }
    return volumes;
}

// The volume that acts at a point, above the surface too: of those whose x/z hold it and whose floor is at or below it, the one with the
// highest floor (the first in scene order on a tie). nullptr when there is none
inline const WaterVolume* waterAt(const std::vector<WaterVolume>& volumes, Vec3 point) {
    const WaterVolume* found = nullptr;
    for (const WaterVolume& v : volumes) {
        if (point.x < v.min.x || point.x > v.max.x || point.z < v.min.z || point.z > v.max.z) continue;
        if (point.y < v.min.y - kWaterFloorSlack) continue;
        if (!found || v.min.y > found->min.y) found = &v;
    }
    return found;
}

// Meters of water above a point, 0 when it is dry
inline f32 waterDepth(const std::vector<WaterVolume>& volumes, Vec3 point) {
    const WaterVolume* v = waterAt(volumes, point);
    return v && point.y < v->max.y ? v->max.y - point.y : 0.0f;
}

// The current at a point (m/s), zero when it is dry. Pass it to move() (sim/Movement.h) so characters drift with it
inline Vec3 waterFlow(const std::vector<WaterVolume>& volumes, Vec3 point) {
    const WaterVolume* v = waterAt(volumes, point);
    return v && point.y < v->max.y ? v->water.flow : Vec3{};
}

// Buoyancy and drag on one body for this tick, by the volume at its center. liftScale multiplies the volume's buoyancy, for kinds that
// float higher or sink. Returns true when the body was in the water and awake
inline bool applyWater(physics::PhysicsWorld& world, const std::vector<WaterVolume>& volumes, physics::BodyId body, f32 dt,
                       f32 liftScale = 1.0f) {
    if (volumes.empty()) return false;
    const WaterVolume* v = waterAt(volumes, world.position(body));
    if (!v) return false;
    physics::BuoyancyDesc water = v->water;
    water.buoyancy *= liftScale;
    return world.applyBuoyancy(body, v->max.y, water, dt);
}

// Every part of a ragdoll by itself, so it floats lying in the water: for bodies nobody moves any more. Returns how many parts were in the water
inline u32 applyWater(physics::PhysicsWorld& world, const std::vector<WaterVolume>& volumes, const Ragdoll& r, f32 dt, f32 liftScale = 1.0f) {
    u32 wet = 0;
    for (u32 i = 0; i < kRagdollParts; ++i) wet += applyWater(world, volumes, r.parts[i], dt, liftScale) ? 1u : 0u;
    return wet;
}

// Call after move() for every Mover: a ragdoll that is knocked down floats and drifts with the current until it gets up. The others need nothing,
// move() holds them up. Returns true when it was in the water
inline bool floatRagdoll(physics::PhysicsWorld& world, const std::vector<WaterVolume>& volumes, const Mover& m, f32 dt, f32 liftScale = 1.0f) {
    if (volumes.empty() || m.mode != MoveMode::Ragdoll || m.ragdoll.limpTicks == 0) return false;
    return applyWater(world, volumes, m.ragdoll, dt, liftScale) > 0;
}

} // namespace mealkit::sim
