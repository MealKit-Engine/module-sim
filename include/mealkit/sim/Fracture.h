#pragma once

#include "mealkit/core/DetMath.h"
#include "mealkit/core/Reflect.h"
#include "mealkit/physics/PhysicsWorld.h"
#include "mealkit/sim/Pool.h"
#include "mealkit/sim/TickTimer.h"

#include <algorithm>
#include <cmath>
#include <vector>

// Things that break (docs/CODING_MODEL.md "Things that break"): a model cut into pieces beforehand stands as one body, and enough hits swap it for
// a rigid body per piece. The pieces are part of the simulation, so everyone sees them in the same place and can stand on and push them. They are
// made in the model's order, go after BreakTuning::life, and the oldest go first when there are more than maxPieces: the work stays bounded.
//   match start: BreakShape per model (asset/Fracture.h breakShape), createBreakable() for each object, in scene order
//   after physics.step():  hitBreakables(world, things, t);                                   // contacts, then the game's own damageBreakable()
//                          stepBreakables(world, things, pieces, shapes, t, tick, onBreak);   // breaks what has had enough, ages the pieces
//                          senseBreakables(world, things, pieces);
//   end of tick:           pieces.endTick([&](BreakPiece& p) { world.destroy(p.body); });     // things never leave their Pool
namespace mealkit::sim {

struct PieceShape {
    Vec3 center;              // where it sits in the whole model
    f32 volume = 0.0f;        // m³ at scale 1
    std::vector<Vec3> points; // convex hull, around center
};
// The same on every peer (from the model file, which is in the content hash), not state
struct BreakShape {
    std::vector<Vec3> hull; // of the whole
    std::vector<PieceShape> pieces;
};

MEALKIT_STRUCT(BreakTuning) {
    MEALKIT_FIELD(f32, strength, 10.0f, "Breaks when its hits add up to this (m/s of impact)|group=Breaking");
    MEALKIT_FIELD(f32, softest, 4.0f, "Hits slower than this do nothing (m/s)");
    MEALKIT_FIELD(f32, burst, 3.0f, "Speed pieces near the hit fly apart with (m/s)|group=Pieces");
    MEALKIT_FIELD(f32, spin, 4.0f, "Turning speed of pieces near the hit (rad/s)");
    MEALKIT_FIELD(f32, density, 300.0f, "Density of the material (kg/m³)");
    MEALKIT_FIELD(f32, friction, 0.7f, "Friction");
    MEALKIT_FIELD(f32, restitution, 0.1f, "Bounce");
    MEALKIT_FIELD(Ticks, life, Ticks::seconds(8.0f), "Pieces disappear after (seconds)");
    MEALKIT_FIELD(u32, maxPieces, 192, "Most pieces at a time (the oldest go first)");
};

MEALKIT_STRUCT(Breakable) {
    MEALKIT_FIELD(u32, entity, 0, "Scene object id");
    MEALKIT_FIELD(u32, shape, 0, "Shape number");
    MEALKIT_FIELD(Vec3, position, {}, "Position");
    MEALKIT_FIELD(Quat, rotation, {}, "Rotation");
    MEALKIT_FIELD(Vec3, scale, (Vec3{1.0f, 1.0f, 1.0f}), "Scale");
    MEALKIT_FIELD(f32, toughness, 1.0f, "Times the strength of the tuning");
    MEALKIT_FIELD(bool, moves, false, "Can be pushed around while whole");
    MEALKIT_FIELD(bool, broken, false, "Broken");
    MEALKIT_FIELD(f32, damage, 0.0f, "Hits so far (m/s)");
    MEALKIT_FIELD(Vec3, hitPoint, {}, "Where the last hit was");
    MEALKIT_FIELD(physics::BodyId, body, physics::kInvalidBody, "Body while whole");
};

MEALKIT_STRUCT(BreakPiece) {
    MEALKIT_FIELD(u32, thing, 0, "Slot of the Breakable it came from");
    MEALKIT_FIELD(u32, piece, 0, "Piece number in the shape");
    MEALKIT_FIELD(TickTimer, end, {}, "Disappears");
    MEALKIT_FIELD(physics::BodyId, body, physics::kInvalidBody, "Body");
    MEALKIT_FIELD(Vec3, position, {}, "Position (the piece's center)");
    MEALKIT_FIELD(Quat, rotation, {}, "Rotation");
};

// Pool capacity for the pieces: what a tick breaks and what it removes to make room are both there until its end
inline u32 breakPieceCapacity(const BreakTuning& t) { return t.maxPieces * 2; }

inline Vec3 scaled(Vec3 v, Vec3 s) { return {v.x * s.x, v.y * s.y, v.z * s.z}; }

// The body of the whole thing, at b.position (match start, and mendBreakables). Without a hull it gets none and can only be broken by damageBreakable()
inline void createBreakableBody(physics::PhysicsWorld& world, Breakable& b, const BreakShape& shape, const BreakTuning& t) {
    std::vector<Vec3> points;
    points.reserve(shape.hull.size());
    for (const Vec3& p : shape.hull) points.push_back(scaled(p, b.scale));
    if (points.empty()) return;
    physics::BodyDesc d;
    d.motion = b.moves ? physics::Motion::Dynamic : physics::Motion::Static;
    d.position = b.position;
    d.rotation = b.rotation;
    d.friction = t.friction;
    d.restitution = t.restitution;
    if (b.moves) {
        f32 volume = 0.0f;
        for (const PieceShape& p : shape.pieces) volume += p.volume;
        d.mass = std::max(volume * std::fabs(b.scale.x * b.scale.y * b.scale.z) * t.density, 0.1f); // const-ok: a body needs a mass
    }
    b.body = world.createConvexHull(points.data(), static_cast<u32>(points.size()), d);
}

// Match start, in a fixed order (scene order). b: entity, shape, position, rotation, scale, toughness, moves
inline Id<Breakable> createBreakable(physics::PhysicsWorld& world, Pool<Breakable>& things, Breakable b, const std::vector<BreakShape>& shapes,
                                     const BreakTuning& t) {
    if (b.shape >= shapes.size()) return {};
    b.hitPoint = b.position;
    createBreakableBody(world, b, shapes[b.shape], t);
    return things.create(b);
}

// A hit of the game's own (an explosion, a push, a tool), in the same m/s as impacts. It breaks in the next stepBreakables()
inline void damageBreakable(Breakable& b, f32 amount, Vec3 from) {
    if (b.broken || amount <= 0.0f) return;
    b.damage += amount;
    b.hitPoint = from;
}

// The impacts of the last physics step. Needs PhysicsWorld::setContactEvents(minSpeed no higher than t.softest, maxPerStep): in a step with more
// hits than maxPerStep the weakest don't count
inline void hitBreakables(const physics::PhysicsWorld& world, Pool<Breakable>& things, const BreakTuning& t) {
    for (const physics::ContactEvent& c : world.contacts()) {
        if (c.speed < t.softest) break; // strongest first
        for (auto [id, b] : things)
            if (!b.broken && b.body != physics::kInvalidBody && (c.a == b.body || c.b == b.body)) damageBreakable(b, c.speed, c.point);
    }
}

// Swaps the whole for its pieces now. Pieces keep the speed the whole had and fly away from the hit point, the nearest fastest
inline void breakApart(physics::PhysicsWorld& world, Id<Breakable> id, Pool<Breakable>& things, Pool<BreakPiece>& pieces, const BreakShape& shape,
                       const BreakTuning& t, u32 tick) {
    Breakable* b = things.get(id);
    if (!b || b->broken) return;
    b->broken = true;
    Vec3 speed, turning;
    if (b->body != physics::kInvalidBody) {
        if (b->moves) speed = world.linearVelocity(b->body), turning = world.angularVelocity(b->body);
        Vec3 lo, hi;
        world.bounds(b->body, lo, hi);
        world.destroy(b->body);
        b->body = physics::kInvalidBody;
        constexpr f32 kReach = 0.1f; // const-ok: what rests on it touches its bounds
        world.wake(lo - Vec3{kReach, kReach, kReach}, hi + Vec3{kReach, kReach, kReach});
    }
    // Room for the new ones: the oldest go (they all live equally long, so the one that ends first)
    const u32 wanted = static_cast<u32>(std::min<size_t>(shape.pieces.size(), t.maxPieces));
    u32 there = 0;
    for (auto [pieceId, p] : pieces) ++there, (void)p, (void)pieceId;
    for (; there + wanted > t.maxPieces; --there) {
        Id<BreakPiece> oldest;
        u32 end = 0xFFFFFFFFu;
        for (auto [pieceId, p] : pieces)
            if (p.end.readyTick < end) oldest = pieceId, end = p.end.readyTick;
        if (!oldest.valid()) break;
        pieces.destroy(oldest);
    }
    f32 size = 0.0f; // from the hit point to the farthest piece
    std::vector<Vec3> centers(wanted);
    for (u32 i = 0; i < wanted; ++i) {
        centers[i] = b->position + rotate(b->rotation, scaled(shape.pieces[i].center, b->scale));
        size = std::max(size, length(centers[i] - b->hitPoint));
    }
    const f32 volumeScale = std::fabs(b->scale.x * b->scale.y * b->scale.z);
    std::vector<Vec3> points;
    for (u32 i = 0; i < wanted && pieces.count() < pieces.capacity(); ++i) {
        const PieceShape& s = shape.pieces[i];
        points.clear();
        for (const Vec3& p : s.points) points.push_back(scaled(p, b->scale));
        physics::BodyDesc d;
        d.position = centers[i];
        d.rotation = b->rotation;
        d.friction = t.friction;
        d.restitution = t.restitution;
        d.mass = std::max(s.volume * volumeScale * t.density, 0.1f); // const-ok: a sliver still needs a mass
        BreakPiece p;
        p.thing = id.slot;
        p.piece = i;
        p.end.start(tick, t.life.value);
        p.position = d.position;
        p.rotation = d.rotation;
        p.body = world.createConvexHull(points.data(), static_cast<u32>(points.size()), d);
        if (p.body == physics::kInvalidBody) continue; // the world is full
        const Vec3 away = centers[i] - b->hitPoint;
        const f32 distance = length(away);
        const Vec3 direction = distance > 1e-4f ? away / distance : Vec3{0.0f, 1.0f, 0.0f}; // const-ok: avoids dividing by 0
        const f32 strength = size > 0.0f ? 1.0f - 0.7f * distance / size : 1.0f; // const-ok: the farthest gets a third
        world.setLinearVelocity(p.body, speed + cross(turning, centers[i] - b->position) + direction * (t.burst * strength));
        world.setAngularVelocity(p.body, turning + Vec3{direction.z, 0.0f, -direction.x} * (t.spin * strength));
        pieces.create(p);
    }
}

// After the hits: breaks what has had enough, in Pool order, and marks pieces whose time is over (Pool::endTick frees them).
// onBreak(id, thing) is called for each one that broke: tick events, scores, drops
template <class OnBreak>
void stepBreakables(physics::PhysicsWorld& world, Pool<Breakable>& things, Pool<BreakPiece>& pieces, const std::vector<BreakShape>& shapes,
                    const BreakTuning& t, u32 tick, OnBreak&& onBreak) {
    for (auto [id, p] : pieces)
        if (p.end.ready(tick)) pieces.destroy(id);
    for (auto [id, b] : things) {
        if (b.broken || b.damage < t.strength * b.toughness || b.damage <= 0.0f) continue;
        breakApart(world, id, things, pieces, shapes[b.shape], t, tick);
        onBreak(id, static_cast<const Breakable&>(b));
    }
}

// After the physics step: positions for the view and the rules
inline void senseBreakables(const physics::PhysicsWorld& world, Pool<Breakable>& things, Pool<BreakPiece>& pieces) {
    for (auto [id, b] : things)
        if (b.moves && !b.broken && b.body != physics::kInvalidBody) b.position = world.position(b.body), b.rotation = world.rotation(b.body);
    for (auto [id, p] : pieces) p.position = world.position(p.body), p.rotation = world.rotation(p.body);
}

// Whole again (a new round): one that was pushed stands where it is given. The pieces go
inline void mendBreakable(physics::PhysicsWorld& world, Breakable& b, const BreakShape& shape, const BreakTuning& t, Vec3 position, Quat rotation) {
    if (b.body != physics::kInvalidBody) world.destroy(b.body);
    b.body = physics::kInvalidBody;
    b.position = b.hitPoint = position;
    b.rotation = rotation;
    b.broken = false;
    b.damage = 0.0f;
    createBreakableBody(world, b, shape, t);
}
inline void clearPieces(Pool<BreakPiece>& pieces) {
    for (auto [id, p] : pieces) pieces.destroy(id), (void)p;
}

// How large a piece is drawn (1, shrinking to 0 over its last `ticks`), so it doesn't vanish at once. alpha: between the last tick and this one
inline f32 pieceScale(const BreakPiece& p, u32 tick, f32 alpha, u32 ticks) {
    const f32 left = static_cast<f32>(p.end.remaining(tick)) - alpha;
    return ticks == 0 ? 1.0f : std::clamp(left / static_cast<f32>(ticks), 0.0f, 1.0f);
}

} // namespace mealkit::sim
