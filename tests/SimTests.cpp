// Unit tests of the sim module, built into the engine's mealkit_tests (engine repo builds only; docs/ENGINE_MODULES.md "Tests").
//   mealkit_tests --only sim
#include <limits>
#include <atomic>

#include "mealkit/core/SystemRegistry.h"
#include "mealkit/core/Composition.h"
#include "mealkit/core/DetMath.h"
#include "mealkit/core/Hash.h"
#include "mealkit/core/Log.h"
#include "mealkit/core/Memory.h"
#include "mealkit/core/Random.h"
#if MEALKIT_TEST_FRONT // front end (bug reports, audio): not in the Linux/macOS headless build
#include "mealkit/platform/ProcessPool.h"
#include <chrono>
#include <thread>
#endif
#include "mealkit/core/Zip.h"
#include "mealkit/jobs/Jobs.h"
#include "mealkit/core/Clock.h"
#include "mealkit/platform/Socket.h"
#include "mealkit/core/Reflect.h"
#include "mealkit/core/TextFormat.h"
#include "mealkit/physics/PhysicsWorld.h"
#include "mealkit/platform/Input.h"
#include "mealkit/platform/Pack.h"
#include "mealkit/platform/Paths.h"
#include "mealkit/sim/Fracture.h"
#include "mealkit/sim/Commands.h"
#include "mealkit/sim/Movement.h"
#include "mealkit/sim/NavGrid.h"
#include "mealkit/sim/NavMesh.h"
#include "mealkit/sim/Pool.h"
#include "mealkit/sim/TickEvents.h"
#include "mealkit/sim/TickTimer.h"
#include "mealkit/sim/Water.h"

#include "TestRegistry.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

using namespace mealkit;

namespace {

struct Item {
    u32 value = 0;
};

u32 countIter(const sim::Pool<Item>& p) {
    u32 n = 0;
    for (auto [id, it] : p) {
        (void)it;
        TEST_CHECK(p.get(id) != nullptr);
        ++n;
    }
    return n;
}

TEST_CASE(sim, pool) {
    using sim::Id;
    using sim::Pool;
    Pool<Item> p;
    p.init(3);
    const Id<Item> a = p.create({1});
    const Id<Item> b = p.create({2});
    TEST_CHECK(a.slot == 0 && b.slot == 1);
    TEST_CHECK(p.get(a) && p.get(a)->value == 1); // get works even on the creation tick
    TEST_CHECK(countIter(p) == 0);                // not in iteration on the creation tick
    p.endTick();
    TEST_CHECK(countIter(p) == 2);

    u32 seen = 0;
    for (auto [id, it] : p) { // created during iteration: not in this tick's iteration
        ++seen;
        if (it.value == 1) p.create({3});
    }
    TEST_CHECK(seen == 2);
    TEST_CHECK(p.count() == 3);

    p.destroy(a);
    p.destroy(a); // deleting twice is ignored
    TEST_CHECK(p.get(a) == nullptr);
    TEST_CHECK(countIter(p) == 1);
    u32 destroyed = 0;
    p.endTick([&](Item& it) {
        TEST_CHECK(it.value == 1);
        ++destroyed;
    });
    TEST_CHECK(destroyed == 1 && p.count() == 2 && countIter(p) == 2);

    const Id<Item> c = p.create({5}); // slot reuse: the old id has a different generation, so it's invalid
    TEST_CHECK(c.slot == 0 && c.generation == 2);
    TEST_CHECK(p.get(a) == nullptr && p.get(c)->value == 5);
    p.destroy(c); // delete on the creation tick
    p.endTick();
    TEST_CHECK(p.count() == 2 && p.get(c) == nullptr);

    Pool<Item> x, y; // same result regardless of deletion order
    x.init(4);
    y.init(4);
    Id<Item> xi[4], yi[4];
    for (u32 i = 0; i < 4; ++i) {
        xi[i] = x.create({i});
        yi[i] = y.create({i});
    }
    x.endTick();
    y.endTick();
    x.destroy(xi[3]);
    x.destroy(xi[1]);
    y.destroy(yi[1]);
    y.destroy(yi[3]);
    x.endTick();
    y.endTick();
    Hasher hx, hy;
    x.hashState(hx);
    y.hashState(hy);
    TEST_CHECK(hx.value == hy.value);
    TEST_CHECK(x.create().slot == y.create().slot);

    // Saved and loaded: the same pool. Any changed byte either still describes a usable pool or is refused, and then nothing is left in it
    const reflect::ContainerOps& ops = Pool<Item>::reflectOps();
    y.destroy(yi[2]);
    reflect::ByteWriter w;
    ops.save(&y, w);
    const std::vector<u8> saved(w.data().begin(), w.data().end());
    Pool<Item> z;
    reflect::ByteReader whole(saved.data(), saved.size());
    TEST_CHECK(ops.load(&z, whole) && whole.atEnd() && z.count() == y.count() && z.create().slot == y.create().slot);
    for (size_t i = 0; i < saved.size(); ++i)
        for (const u8 change : {u8(0x01), u8(0x80), u8(0xFF)}) {
            std::vector<u8> damaged = saved;
            damaged[i] ^= change;
            reflect::ByteReader r(damaged.data(), damaged.size());
            Pool<Item> d;
            if (!ops.load(&d, r)) {
                TEST_CHECK(d.capacity() == 0 && d.count() == 0);
                continue;
            }
            for (auto [id, it] : d) it.value = 1;
            d.endTick();
            if (d.count() < d.capacity()) d.create();
        }
}

TEST_CASE(sim, tick_timer_and_events) {
    sim::TickTimer t;
    TEST_CHECK(t.ready(0));
    t.start(10, 15);
    TEST_CHECK(!t.ready(24) && t.ready(25) && t.remaining(20) == 5 && t.remaining(30) == 0);

    sim::TickEvents<Item, 2> ev;
    ev.push({1});
    ev.push({2});
    TEST_CHECK(ev.size() == 2);
    ev.clear();
    TEST_CHECK(ev.size() == 0 && ev.begin() == ev.end());
}

// Movement modes: each mode walks on the ground, the kinematic one climbs a step, and a snapshot as bytes
// (with a character created and destroyed after it) restores the same per-tick hashes in another world
TEST_CASE(sim, movement_modes) {
    struct Run {
        physics::PhysicsWorld w;
        sim::Mover movers[3];
    };
    const sim::MoveTuning tuning;
    auto build = [&](Run& r) {
        r.w.init(1024, 2);
        r.w.setGravity({0.0f, -20.0f, 0.0f});
        physics::BodyDesc ground;
        ground.motion = physics::Motion::Static;
        ground.position = {0.0f, -0.5f, 0.0f};
        r.w.createBox({30.0f, 0.5f, 30.0f}, ground);
        ground.position = {0.0f, 0.15f, 6.0f}; // a 0.3 m step across every lane
        r.w.createBox({30.0f, 0.15f, 1.0f}, ground);
        for (u32 i = 0; i < 3; ++i) {
            sim::MoverShape shape;
            shape.position = {static_cast<f32>(i) * 3.0f, 1.0f, 0.0f};
            r.movers[i] = sim::createMover(r.w, static_cast<sim::MoveMode>(i), shape, tuning);
        }
    };
    auto run = [&](Run& r, int from, int ticks) {
        std::vector<u64> hashes;
        for (int t = from; t < from + ticks; ++t) {
            sim::MoveIntent intent;
            intent.wish = {0.0f, 0.0f, t >= 60 && t < 120 ? 1.0f : 0.0f}; // stand, walk for 2 s, stand onto the step
            intent.jump = t == 40;
            for (sim::Mover& m : r.movers) sim::move(r.w, m, intent, tuning, 1.0f, {0.0f, -20.0f, 0.0f}, 1.0f / 30.0f);
            r.w.step(1.0f / 30.0f, 2);
            Vec3 p, v;
            for (sim::Mover& m : r.movers) sim::senseMover(r.w, m, tuning, p, v);
            Hasher h;
            r.w.hashState(h);
            hashes.push_back(h.value);
        }
        return hashes;
    };
    Run a;
    build(a);
    run(a, 0, 35);
    Vec3 p, v;
    for (sim::Mover& m : a.movers) {
        sim::senseMover(a.w, m, tuning, p, v);
        TEST_CHECK(m.grounded == 1u);
        TEST_CHECK(p.y > 0.8f && p.y < 1.5f); // standing, not sunk or flying (floating hovers a little)
    }
    physics::PhysicsSnapshot snap, received;
    a.w.save(snap);
    std::vector<u8> bytes;
    snap.write(bytes);
    TEST_CHECK(received.read(bytes.data(), bytes.size()));

    const std::vector<u64> first = run(a, 35, 60);
    sim::senseMover(a.w, a.movers[0], tuning, p, v);
    TEST_CHECK(p.z > 6.0f && p.y > 1.1f); // kinematic walked up onto the step
    Run b;
    build(b);
    sim::Mover extra = sim::createMover(b.w, sim::MoveMode::Kinematic, {}, tuning); // different state before loading
    sim::destroyMover(b.w, extra);
    b.w.clearBodies();
    TEST_CHECK(b.w.restore(received));
    // Movers' own fields (grounded, gap) are game state that the game's snapshot carries: take them from a second run at tick 35
    Run c;
    build(c);
    run(c, 0, 35);
    for (u32 i = 0; i < 3; ++i) b.movers[i] = c.movers[i];
    TEST_CHECK(run(b, 35, 60) == first);
}

// Driven movement (root motion): every mode goes at exactly the given velocity, a wall still stops it, jump is ignored, and driveVertical lifts
// it off the ground. Without `driven` the other new fields change nothing
TEST_CASE(sim, driven_movement) {
    const sim::MoveTuning tuning;
    const Vec3 gravity{0.0f, -20.0f, 0.0f};
    const f32 dt = 1.0f / 30.0f;
    for (u32 mode = 0; mode < 4; ++mode) {
        physics::PhysicsWorld w;
        w.init(256, 1);
        w.setGravity(gravity);
        physics::BodyDesc ground;
        ground.motion = physics::Motion::Static;
        ground.position = {0.0f, -0.5f, 0.0f};
        w.createBox({30.0f, 0.5f, 30.0f}, ground);
        ground.position = {0.0f, 1.5f, 5.0f}; // wall from z 4.5
        w.createBox({30.0f, 1.5f, 0.5f}, ground);
        sim::MoverShape shape;
        shape.position = {0.0f, 1.0f, 0.0f};
        shape.group = 1;
        sim::Mover m = sim::createMover(w, static_cast<sim::MoveMode>(mode), shape, tuning);
        Vec3 p, v;
        const auto run = [&](int ticks, const sim::MoveIntent& intent) {
            bool jumped = false;
            for (int t = 0; t < ticks; ++t) {
                jumped = sim::move(w, m, intent, tuning, 1.0f, gravity, dt) || jumped;
                w.step(dt, 2);
                sim::senseMover(w, m, tuning, p, v);
            }
            return jumped;
        };
        sim::MoveIntent stand;
        stand.drive = {9.0f, 9.0f, 9.0f}; // ignored: not driven
        run(40, stand);
        const Vec3 from = p;
        TEST_CHECK(std::fabs(from.x) < 0.2f && std::fabs(from.z) < 0.2f && m.grounded == 1u);
        sim::MoveIntent drive;
        drive.driven = true;
        drive.drive = {0.0f, 50.0f, 3.0f}; // y is ignored without driveVertical
        drive.jump = true;
        TEST_CHECK(!run(30, drive));
        const f32 slack = mode == static_cast<u32>(sim::MoveMode::Ragdoll) ? 0.4f : 0.02f; // its limbs pull on the pelvis
        TEST_CHECK(std::fabs(p.z - from.z - 3.0f) < slack && std::fabs(p.y - from.y) < 0.15f); // 1 s at 3 m/s, from the first tick on
        run(60, drive);
        TEST_CHECK(p.z < 4.5f); // stopped by the wall
        drive.driveVertical = true;
        drive.drive = {0.0f, 2.0f, 0.0f};
        const f32 floorY = p.y;
        run(15, drive);
        TEST_CHECK(p.y > floorY + 0.5f && p.y < floorY + 1.2f && m.grounded == 0u);
    }
}

// Moving platforms: every mode is carried up, over a corner and along, stays on when the platform stops or sinks, walks on it and jumps off it
TEST_CASE(sim, platform_riding) {
    const sim::MoveTuning tuning;
    const Vec3 gravity{0.0f, -20.0f, 0.0f};
    const f32 dt = 1.0f / 30.0f;
    for (u32 mode = 0; mode < 4; ++mode) {
        physics::PhysicsWorld w;
        w.init(256, 1);
        w.setGravity(gravity);
        physics::BodyDesc desc;
        desc.motion = physics::Motion::Static;
        desc.position = {0.0f, -10.0f, 0.0f};
        w.createBox({30.0f, 0.5f, 30.0f}, desc);
        desc.motion = physics::Motion::Kinematic;
        desc.position = {0.0f, -0.25f, 0.0f};
        const physics::BodyId platform = w.createBox({2.0f, 0.25f, 2.0f}, desc);
        sim::MoverShape shape;
        shape.position = {0.0f, 1.0f, 0.0f};
        shape.group = 1;
        sim::Mover m = sim::createMover(w, static_cast<sim::MoveMode>(mode), shape, tuning);
        Vec3 p, v;
        const auto run = [&](int ticks, Vec3 velocity, Vec3 wish = {}, bool jump = false) {
            int off = 0;
            for (int t = 0; t < ticks; ++t) {
                w.setLinearVelocity(platform, velocity);
                sim::MoveIntent intent;
                intent.wish = wish;
                intent.jump = jump && t == 0;
                intent.rides = sim::standsOn(w, m, tuning, &platform, 1, intent.ride);
                off += intent.rides ? 0 : 1;
                sim::move(w, m, intent, tuning, 1.0f, gravity, dt);
                w.step(dt, 2);
                sim::senseMover(w, m, tuning, p, v);
            }
            return off;
        };
        const auto above = [&] { return p - w.position(platform); };
        const auto carried = [&](int off) {
            const Vec3 at = above();
            return off == 0 && std::fabs(at.x) < 0.35f && std::fabs(at.z) < 0.35f && at.y > 0.9f && at.y < 1.6f;
        };
        run(40, {});
        TEST_CHECK(m.grounded == 1u);
        TEST_CHECK(carried(run(45, {0.0f, 3.0f, 0.0f})));  // up
        TEST_CHECK(carried(run(45, {3.0f, 0.5f, 0.0f})));  // along: no slipping off, no hop at the corner
        TEST_CHECK(carried(run(30, {})));                  // stops
        TEST_CHECK(carried(run(45, {-1.0f, -3.0f, 0.0f}))); // down
        run(10, {2.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.2f});   // walks across while carried
        TEST_CHECK(above().z > 0.05f && std::fabs(above().x) < 0.5f);
        run(4, {2.0f, 1.0f, 0.0f}, {}, true);
        TEST_CHECK(above().y > 1.5f); // jumped off
    }
}

// Active ragdoll: 4 ragdolls stand up, walk, get knocked down and get up again; a snapshot as bytes (with a ragdoll
// created and destroyed after it, which reorders joints) restores the same per-tick hashes, and thread count doesn't matter
TEST_CASE(sim, ragdoll_movement) {
    struct Run {
        physics::PhysicsWorld w;
        sim::Mover movers[4];
    };
    const sim::MoveTuning tuning;
    const Vec3 gravity{0.0f, -20.0f, 0.0f};
    const f32 dt = 1.0f / 30.0f;
    auto build = [&](Run& r, u32 threads) {
        r.w.init(1024, threads);
        r.w.setGravity(gravity);
        physics::BodyDesc ground;
        ground.motion = physics::Motion::Static;
        ground.position = {0.0f, -0.5f, 0.0f};
        r.w.createBox({30.0f, 0.5f, 30.0f}, ground);
        for (u32 i = 0; i < 4; ++i) {
            sim::MoverShape shape;
            shape.position = {static_cast<f32>(i) * 2.0f, 0.95f, 0.0f};
            shape.group = i + 1;
            r.movers[i] = sim::createMover(r.w, sim::MoveMode::Ragdoll, shape, tuning);
        }
    };
    f64 stepSeconds = 0.0;
    auto run = [&](Run& r, int from, int ticks) {
        std::vector<u64> hashes;
        for (int t = from; t < from + ticks; ++t) {
            sim::MoveIntent intent;
            intent.wish = {0.0f, 0.0f, t >= 60 && t < 120 ? 1.0f : 0.0f}; // stand, walk for 2 s, stand
            if (t == 150) sim::knockRagdoll(r.w, r.movers[1], 30, {6.0f, 4.0f, 0.0f});
            const f64 start = nowSeconds();
            for (sim::Mover& m : r.movers) sim::move(r.w, m, intent, tuning, 1.0f, gravity, dt);
            r.w.step(dt, 2);
            Vec3 p, v;
            for (sim::Mover& m : r.movers) sim::senseMover(r.w, m, tuning, p, v);
            stepSeconds += nowSeconds() - start;
            Hasher h;
            r.w.hashState(h);
            hashes.push_back(h.value);
        }
        return hashes;
    };
    auto upright = [](const physics::PhysicsWorld& w, const sim::Mover& m) {
        return rotate(w.rotation(m.body), Vec3{0.0f, 1.0f, 0.0f}).y; // 1 = pelvis level
    };
    Run a;
    build(a, 2);
    TEST_CHECK(a.w.jointCount() == 4 * sim::kRagdollJoints);
    run(a, 0, 60);
    Vec3 p, v;
    for (sim::Mover& m : a.movers) {
        sim::senseMover(a.w, m, tuning, p, v);
        TEST_CHECK(m.grounded == 1u);
        TEST_CHECK(p.y > 0.8f && p.y < 1.2f); // standing capsule center ~0.9 m
        TEST_CHECK(upright(a.w, m) > 0.95f);
    }
    run(a, 60, 90);
    sim::senseMover(a.w, a.movers[0], tuning, p, v);
    TEST_CHECK(p.z > 6.0f);                          // walked forward
    TEST_CHECK(upright(a.w, a.movers[0]) > 0.9f);
    const f64 perTick = stepSeconds / 150.0 * 1000.0;
    std::printf("  4 ragdolls (44 bodies, 40 joints): %.3f ms per tick\n", perTick);

    physics::PhysicsSnapshot snap, received;
    a.w.save(snap);
    std::vector<u8> bytes;
    snap.write(bytes);
    TEST_CHECK(received.read(bytes.data(), bytes.size()));
    const sim::Mover saved[4] = {a.movers[0], a.movers[1], a.movers[2], a.movers[3]};
    // After the snapshot: an extra ragdoll comes and goes (Jolt swap-removes its joints), then the knockdown
    sim::MoverShape extraShape;
    extraShape.position = {-4.0f, 0.95f, 0.0f};
    extraShape.group = 9;
    sim::Mover extra = sim::createMover(a.w, sim::MoveMode::Ragdoll, extraShape, tuning);
    a.w.destroyJoint(extra.ragdoll.joints[3]); // out of order on purpose
    sim::destroyMover(a.w, extra);
    TEST_CHECK(a.w.restore(snap)); // back to the snapshot in the same world
    for (u32 i = 0; i < 4; ++i) a.movers[i] = saved[i];
    const std::vector<u64> first = run(a, 150, 60);
    TEST_CHECK(a.movers[1].ragdoll.limpTicks == 0u);
    sim::senseMover(a.w, a.movers[1], tuning, p, v);
    TEST_CHECK(upright(a.w, a.movers[1]) > 0.8f); // got up again within a second after the knockdown

    Run b;
    build(b, 4); // other thread count, restored from bytes
    b.w.clearBodies();
    TEST_CHECK(b.w.restore(received));
    for (u32 i = 0; i < 4; ++i) b.movers[i] = saved[i];
    TEST_CHECK(run(b, 150, 60) == first);
}

// Nav grid: a 0.4 m wall between two open areas falls between two rows of 0.5 m cell centres. The bake still blocks it,
// so findPath goes around its end; with no gap the goal is unreachable; two bakes give the same grid
// move.maxSlope for Floating: a 20 degree ramp is walked up, a 60 degree one is a wall (the move into it is dropped), and the nav bake
// leaves the steep one out with the same angle
TEST_CASE(sim, floating_max_slope) {
    physics::PhysicsWorld w;
    w.init(64, 2);
    w.setGravity({0.0f, -20.0f, 0.0f});
    physics::BodyDesc d;
    d.motion = physics::Motion::Static;
    d.position = {0.0f, -0.5f, 0.0f};
    w.createBox({20.0f, 0.5f, 20.0f}, d);
    const f32 degrees[2] = {20.0f, 60.0f};
    const f32 half = 3.0f; // ramp half length
    for (u32 i = 0; i < 2; ++i) {
        const f32 a = degrees[i] * (3.14159265f / 180.0f);
        d.position = {static_cast<f32>(i) * 6.0f, std::sin(a) * half, 2.0f + std::cos(a) * half};
        d.rotation = quatFromAxisAngle({1.0f, 0.0f, 0.0f}, -a);
        w.createBox({1.5f, 0.05f, half}, d);
    }
    w.optimize();
    sim::MoveTuning tuning;
    sim::Mover movers[2];
    for (u32 i = 0; i < 2; ++i) {
        sim::MoverShape shape;
        shape.position = {static_cast<f32>(i) * 6.0f, 1.0f, 0.0f};
        movers[i] = sim::createMover(w, sim::MoveMode::Floating, shape, tuning);
    }
    Vec3 p[2], v;
    f32 top[2] = {0.0f, 0.0f};
    for (int t = 0; t < 150; ++t) {
        sim::MoveIntent intent;
        intent.wish = {0.0f, 0.0f, t >= 20 ? 1.0f : 0.0f};
        for (sim::Mover& m : movers) sim::move(w, m, intent, tuning, 1.0f, {0.0f, -20.0f, 0.0f}, 1.0f / 30.0f);
        w.step(1.0f / 30.0f, 2);
        for (u32 i = 0; i < 2; ++i) {
            sim::senseMover(w, movers[i], tuning, p[i], v);
            top[i] = std::max(top[i], p[i].y);
        }
    }
    std::printf("  floating: highest on the 20 deg ramp %.2f, on the 60 deg one %.2f (stopped at z %.2f)\n", top[0], top[1], p[1].z);
    TEST_CHECK(top[0] > 2.5f); // up the gentle ramp (it walks off the far end later)
    TEST_CHECK(top[1] < 1.6f && p[1].z < 3.0f); // stopped at the foot of the steep one

    sim::NavBakeSettings s;
    s.maxSlope = tuning.maxSlope;
    const sim::NavGrid g = sim::bakeNavGrid(w, {-2.0f, -1.0f, -1.0f}, {8.0f, 7.0f, 8.0f}, s);
    const auto floorAt = [&](f32 x, f32 z) {
        const u32 cx = static_cast<u32>((x + 2.0f) / g.cellSize), cz = static_cast<u32>((z + 1.0f) / g.cellSize);
        for (u32 l = 0; l < g.layers; ++l)
            if (g.walkable(g.node(cx, cz, l)) && g.height[g.node(cx, cz, l)] > 0.3f) return true;
        return false;
    };
    TEST_CHECK(floorAt(0.0f, 4.5f));  // on the 20 degree ramp
    TEST_CHECK(!floorAt(6.0f, 3.0f)); // on the 60 degree ramp
}

// Water volumes come from the scene's `water` objects; applyWater floats bodies by the volume they are in and lets heavy kinds sink
TEST_CASE(sim, water_volumes) {
    scene::Scene s;
    scene::Entity& pool = s.add(scene::kTypeWater, "pool"); // surface at y = 0, floor at -4
    pool.position = {0.0f, -2.0f, 0.0f};
    pool.scale = {20.0f, 4.0f, 20.0f};
    scene::Entity& balcony = s.add(scene::kTypeWater, "balcony pool"); // above it: surface at 7, floor at 5
    balcony.position = {8.0f, 6.0f, 0.0f};
    balcony.scale = {4.0f, 2.0f, 4.0f};
    balcony.fields = {{"buoyancy", "3"}};
    const std::vector<sim::WaterVolume> water = sim::readWaterVolumes(s);
    TEST_CHECK(water.size() == 2 && water[0].max.y == 0.0f && water[0].water.buoyancy == 1.5f && water[1].water.buoyancy == 3.0f);
    TEST_CHECK(sim::waterDepth(water, {0.0f, -1.5f, 0.0f}) == 1.5f);
    TEST_CHECK(sim::waterDepth(water, {0.0f, 1.0f, 0.0f}) == 0.0f);   // above the surface
    TEST_CHECK(sim::waterDepth(water, {30.0f, -1.0f, 0.0f}) == 0.0f); // beside it
    TEST_CHECK(sim::waterDepth(water, {0.0f, -4.05f, 0.0f}) > 4.0f);  // feet resting on the bed still count
    TEST_CHECK(sim::waterDepth(water, {0.0f, -5.0f, 0.0f}) == 0.0f);  // a room under the pool is dry
    TEST_CHECK(sim::waterAt(water, {8.0f, 7.5f, 0.0f}) == &water[1]); // the nearest floor below wins
    TEST_CHECK(sim::waterAt(water, {8.0f, -1.0f, 0.0f}) == &water[0]);
    TEST_CHECK(sim::waterDepth(water, {8.0f, 6.0f, 0.0f}) == 1.0f);

    { // a current carries a floating body and isn't felt above the surface
        scene::Scene river;
        scene::Entity& e = river.add(scene::kTypeWater, "river");
        e.position = {0.0f, -2.0f, 0.0f};
        e.scale = {200.0f, 4.0f, 20.0f};
        e.fields = {{"flow", "2 5 0"}};
        const std::vector<sim::WaterVolume> flowing = sim::readWaterVolumes(river);
        TEST_CHECK(sim::waterFlow(flowing, {0.0f, -1.0f, 0.0f}).x == 2.0f && sim::waterFlow(flowing, {0.0f, -1.0f, 0.0f}).y == 0.0f);
        TEST_CHECK(sim::waterFlow(flowing, {0.0f, 1.0f, 0.0f}).x == 0.0f);
        physics::PhysicsWorld rw;
        rw.init(8, 1);
        rw.setGravity({0.0f, -20.0f, 0.0f});
        physics::BodyDesc rd;
        rd.position = {0.0f, 0.0f, 0.0f};
        const physics::BodyId raft = rw.createBox({0.4f, 0.4f, 0.4f}, rd);
        for (int t = 0; t < 300; ++t) {
            sim::applyWater(rw, flowing, raft, 1.0f / 30.0f);
            rw.step(1.0f / 30.0f, 2);
        }
        TEST_CHECK(rw.position(raft).x > 8.0f && std::abs(rw.position(raft).z) < 1.0f);
    }

    physics::PhysicsWorld w;
    w.init(64, 1);
    w.setGravity({0.0f, -20.0f, 0.0f});
    physics::BodyDesc d;
    d.position = {0.0f, 1.0f, 0.0f};
    const physics::BodyId floats = w.createBox({0.4f, 0.4f, 0.4f}, d);
    d.position = {4.0f, 1.0f, 0.0f};
    const physics::BodyId sinks = w.createBox({0.4f, 0.4f, 0.4f}, d);
    d.position = {30.0f, 1.0f, 0.0f};
    const physics::BodyId outside = w.createBox({0.4f, 0.4f, 0.4f}, d);
    for (int t = 0; t < 300; ++t) {
        sim::applyWater(w, water, floats, 1.0f / 30.0f);
        sim::applyWater(w, water, sinks, 1.0f / 30.0f, 0.4f); // 1.5 * 0.4 = 0.6: heavier than water
        sim::applyWater(w, water, outside, 1.0f / 30.0f);
        w.step(1.0f / 30.0f, 2);
    }
    TEST_CHECK(w.position(floats).y > -0.5f && w.position(floats).y < 0.3f);
    TEST_CHECK(w.position(sinks).y < -4.0f);
    TEST_CHECK(w.position(outside).y < -20.0f);
}

// Kinematic characters swim at the surface, jump out of it and wade in the shallows; every mode wades; a snapshot replays the same
TEST_CASE(sim, water_movement) {
    constexpr f32 kDt = 1.0f / 30.0f;
    const Vec3 gravity{0.0f, -20.0f, 0.0f};
    const sim::MoveTuning tuning;
    const sim::SwimTuning swim;
    scene::Scene s;
    scene::Entity& deep = s.add(scene::kTypeWater, "deep"); // x < 20: surface 0, bed -4
    deep.position = {0.0f, -2.0f, 0.0f};
    deep.scale = {40.0f, 4.0f, 200.0f};
    scene::Entity& shallow = s.add(scene::kTypeWater, "shallow"); // around x = 40: 0.5 m on the same bed
    shallow.position = {40.0f, -3.75f, 0.0f};
    shallow.scale = {20.0f, 0.5f, 200.0f};
    const std::vector<sim::WaterVolume> water = sim::readWaterVolumes(s);

    physics::PhysicsWorld w;
    w.init(64, 1);
    w.setGravity(gravity);
    physics::BodyDesc bed;
    bed.motion = physics::Motion::Static;
    bed.position = {0.0f, -4.5f, 0.0f};
    w.createBox({80.0f, 0.5f, 120.0f}, bed);
    // 0: swimmer (deep), 1: wader (shallow), 2: dry, 3: a Capsule in the shallows
    const f32 x[4] = {0.0f, 40.0f, 60.0f, 44.0f};
    sim::Mover movers[4];
    for (u32 i = 0; i < 4; ++i) {
        sim::MoverShape shape;
        shape.position = {x[i], i == 0 ? 2.0f : -3.0f, 0.0f};
        movers[i] = sim::createMover(w, i == 3 ? sim::MoveMode::Capsule : sim::MoveMode::Kinematic, shape, tuning);
    }
    Vec3 p[4], v[4];
    for (u32 i = 0; i < 4; ++i) sim::senseMover(w, movers[i], tuning, p[i], v[i]);
    auto depth = [&](u32 i) { return sim::waterDepth(water, p[i] - Vec3{0.0f, movers[i].halfHeight, 0.0f}); };
    bool jumped = false;
    auto tick = [&](f32 walk, bool jump) {
        sim::MoveIntent intent;
        intent.wish = {0.0f, 0.0f, walk};
        intent.jump = jump;
        for (u32 i = 0; i < 4; ++i)
            jumped |= sim::move(w, movers[i], intent, tuning, 1.0f, gravity, kDt, depth(i), swim) && i == 0;
        w.step(kDt, 2);
        for (u32 i = 0; i < 4; ++i) sim::senseMover(w, movers[i], tuning, p[i], v[i]);
    };
    for (int t = 0; t < 120; ++t) tick(0.0f, false);
    const f32 floating = swim.floatAt * 1.8f; // the default shape is 1.8 m tall
    TEST_CHECK(std::abs(depth(0) - floating) < 0.1f);
    TEST_CHECK(sim::swimming(movers[0], depth(0)) && movers[0].grounded == 0u);
    TEST_CHECK(!sim::swimming(movers[1], depth(1)) && depth(1) > 0.3f && movers[1].grounded == 1u);
    TEST_CHECK(depth(2) == 0.0f);

    for (int t = 0; t < 45; ++t) tick(1.0f, false);
    TEST_CHECK(std::abs(v[0].z - tuning.speed * swim.speed) < 0.2f);
    TEST_CHECK(std::abs(v[1].z - tuning.speed * swim.wadeSpeed) < 0.2f);
    TEST_CHECK(std::abs(v[2].z - tuning.speed) < 0.2f);
    TEST_CHECK(std::abs(v[3].z - tuning.speed * swim.wadeSpeed) < 0.2f);
    TEST_CHECK(std::abs(depth(0) - floating) < 0.1f); // still at the surface while swimming

    { // a current: the swimmer goes with it, the wader by the part of its height under water, dry ground not at all
        auto carried = [&](u32 i) {
            for (int t = 0; t < 45; ++t) sim::move(w, movers[i], {}, tuning, 1.0f, gravity, kDt, depth(i), swim, {2.0f, 0.0f, 0.0f}),
                w.step(kDt, 2), sim::senseMover(w, movers[i], tuning, p[i], v[i]);
            return v[i].x;
        };
        const f32 swimmer = carried(0), wader = carried(1), dry = carried(2);
        TEST_CHECK(std::abs(swimmer - 2.0f) < 0.2f);
        TEST_CHECK(wader > 0.3f && wader < 1.2f);
        TEST_CHECK(std::abs(dry) < 0.05f);
        for (int t = 0; t < 45; ++t) tick(0.0f, false); // settle again
    }

    physics::PhysicsSnapshot snap;
    w.save(snap);
    const sim::Mover saved[4] = {movers[0], movers[1], movers[2], movers[3]};
    const Vec3 savedP[4] = {p[0], p[1], p[2], p[3]};
    auto jumpRun = [&](f32& highest) {
        std::vector<u64> hashes;
        highest = -100.0f;
        for (int t = 0; t < 45; ++t) {
            tick(0.0f, t < 2);
            highest = std::max(highest, p[0].y - movers[0].halfHeight); // the swimmer's feet
            Hasher h;
            w.hashState(h);
            hashes.push_back(h.value);
        }
        return hashes;
    };
    f32 highest = 0.0f, again = 0.0f;
    jumped = false;
    const std::vector<u64> first = jumpRun(highest);
    TEST_CHECK(jumped && highest > 0.2f); // out of the water: enough to get onto a ledge level with the surface
    TEST_CHECK(std::abs(depth(0) - floating) < 0.15f); // and back to floating
    TEST_CHECK(w.restore(snap));
    for (u32 i = 0; i < 4; ++i) movers[i] = saved[i], p[i] = savedP[i];
    TEST_CHECK(jumpRun(again) == first && again == highest);
}

TEST_CASE(sim, navgrid_thin_wall) {
    auto bake = [](physics::PhysicsWorld& w, f32 wallEndZ) {
        w.init(64, 1);
        physics::BodyDesc d;
        d.motion = physics::Motion::Static;
        d.position = {0.0f, -0.5f, 0.0f};
        w.createBox({6.0f, 0.5f, 6.0f}, d);
        const f32 halfZ = (wallEndZ + 6.0f) * 0.5f;
        d.position = {0.0f, 1.5f, wallEndZ - halfZ}; // x -0.2..0.2: between the centres at -0.25 and 0.25
        w.createBox({0.2f, 1.5f, halfZ}, d);
        w.optimize();
        return sim::bakeNavGrid(w, {-5.0f, -1.0f, -5.0f}, {5.0f, 4.0f, 5.0f}, sim::NavBakeSettings{});
    };
    physics::PhysicsWorld w;
    const sim::NavGrid g = bake(w, 2.0f); // wall from z = -6 to 2, gap of 3 m at z 2..5
    TEST_CHECK(g.width == 20 && g.depth == 20);
    for (u32 z = 0; z < 14; ++z) // rows with centres up to z = 1.75
        for (u32 x = 9; x <= 10; ++x) TEST_CHECK(g.layerNear(x, z, 0.0f, 0.5f) == sim::NavGrid::kNone);
    sim::NavSearch search;
    Vec3 points[64];
    u32 count = 0;
    TEST_CHECK(sim::findPath(g, search, {-3.0f, 0.0f, -3.0f}, {3.0f, 0.0f, -3.0f}, points, 64, count) == sim::PathResult::Found);
    TEST_CHECK(count > 1);
    Vec3 prev{-3.0f, 0.0f, -3.0f};
    bool aroundEnd = true;
    for (u32 i = 0; i < count; ++i) { // every segment that crosses x = 0 does so past the wall's end
        const Vec3 p = points[i];
        if ((prev.x < 0.0f) != (p.x < 0.0f)) {
            const f32 t = prev.x / (prev.x - p.x);
            aroundEnd = aroundEnd && prev.z + (p.z - prev.z) * t > 2.0f;
        }
        prev = p;
    }
    TEST_CHECK(aroundEnd);
    TEST_CHECK(std::abs(points[count - 1].x - 3.0f) < 0.5f && std::abs(points[count - 1].z + 3.0f) < 0.5f);

    physics::PhysicsWorld again;
    const sim::NavGrid g2 = bake(again, 2.0f);
    Hasher h1, h2;
    g.hash(h1);
    g2.hash(h2);
    TEST_CHECK(h1.value == h2.value);

    physics::PhysicsWorld closed;
    const sim::NavGrid g3 = bake(closed, 6.0f); // wall across the whole area
    TEST_CHECK(sim::findPath(g3, search, {-3.0f, 0.0f, -3.0f}, {3.0f, 0.0f, -3.0f}, points, 64, count) != sim::PathResult::Found);

    physics::PhysicsWorld big; // bake time for a 64 m map with 0.4 m walls every 4 m
    big.init(256, 1);
    physics::BodyDesc d;
    d.motion = physics::Motion::Static;
    d.position = {0.0f, -0.5f, 0.0f};
    big.createBox({33.0f, 0.5f, 33.0f}, d);
    for (int i = -7; i <= 7; ++i) {
        d.position = {static_cast<f32>(i) * 4.0f, 1.5f, -4.0f};
        big.createBox({0.2f, 1.5f, 24.0f}, d);
    }
    big.optimize();
    const f64 start = nowSeconds();
    const sim::NavGrid gb = sim::bakeNavGrid(big, {-32.0f, -1.0f, -32.0f}, {32.0f, 4.0f, 32.0f}, sim::NavBakeSettings{});
    std::printf("  nav bake 64 m (%u x %u cells): %.1f ms\n", gb.width, gb.depth, (nowSeconds() - start) * 1000.0);
}

// Three quads in an L: (0,0)-(4,4), (4,0)-(8,4), (4,4)-(8,8) m. A straight line from the first to the last leaves the mesh, so the route bends at (4, 4).
sim::NavMesh navMeshL(bool clockwise) {
    std::vector<sim::NavVert> v;
    for (i32 r = 0; r < 3; ++r) {
        for (i32 c = 0; c < 3; ++c) v.push_back({c * 4000, 0, r * 4000});
    }
    std::vector<u32> idx = {0, 1, 4, 3, 1, 2, 5, 4, 4, 5, 8, 7};
    if (clockwise) {
        for (u32 p = 0; p < 3; ++p) std::reverse(idx.begin() + p * 4, idx.begin() + p * 4 + 4);
    }
    sim::NavMesh m;
    TEST_CHECK(m.init(v, {4, 4, 4}, idx));
    return m;
}

TEST_CASE(sim, navmesh_path) {
    for (int cw = 0; cw < 2; ++cw) { // the winding of the input doesn't matter
        const sim::NavMesh m = navMeshL(cw != 0);
        sim::NavMeshSearch search;
        Vec3 out[8];
        u32 n = 0;
        TEST_CHECK(sim::findNavPath(m, search, {1.0f, 0.0f, 3.5f}, {7.0f, 0.0f, 7.5f}, out, 8, n) == sim::PathResult::Found);
        TEST_CHECK(n == 2 && out[0].x == 4.0f && out[0].z == 4.0f && out[1].x == 7.0f && out[1].z == 7.5f);
        TEST_CHECK(sim::findNavPath(m, search, {1.0f, 0.0f, 1.0f}, {7.0f, 0.0f, 3.0f}, out, 8, n) == sim::PathResult::Found && n == 1);
        TEST_CHECK(sim::findNavPath(m, search, {7.5f, 0.0f, 7.5f}, {1.0f, 0.0f, 3.5f}, out, 8, n) == sim::PathResult::Found && n == 2 &&
                   out[0].x == 4.0f && out[0].z == 4.0f);
        TEST_CHECK(sim::findNavPath(m, search, {1.0f, 0.0f, 3.5f}, {7.0f, 0.0f, 7.5f}, out, 1, n) == sim::PathResult::Found && n == 1); // maxPoints
    }
}

TEST_CASE(sim, navmesh_serialize_and_validate) {
    const sim::NavMesh m = navMeshL(false);
    const std::vector<u8> bytes = m.serialize();
    sim::NavMesh back;
    TEST_CHECK(back.deserialize(bytes.data(), bytes.size()));
    Hasher h1, h2;
    m.hash(h1);
    back.hash(h2);
    TEST_CHECK(h1.value == h2.value && back.links == m.links);

    std::vector<u8> bad = bytes;
    bad.pop_back();
    sim::NavMesh x;
    TEST_CHECK(!x.deserialize(bad.data(), bad.size()) && x.empty());
    bad = bytes;
    bad[0] ^= 1; // magic
    TEST_CHECK(!x.deserialize(bad.data(), bad.size()));
    bad = bytes;
    bad[20 + 9 * 12] = 99; // a polygon with 99 corners
    TEST_CHECK(!x.deserialize(bad.data(), bad.size()));

    // Concave, beyond the coordinate limit, no area, a bad index
    TEST_CHECK(!x.init({{0, 0, 0}, {4000, 0, 0}, {1000, 0, 1000}, {0, 0, 4000}}, {4}, {0, 1, 2, 3}));
    TEST_CHECK(!x.init({{0, 0, 0}, {600000, 0, 0}, {0, 0, 1000}}, {3}, {0, 1, 2}));
    TEST_CHECK(!x.init({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}}, {3}, {0, 1, 2}));
    TEST_CHECK(!x.init({{0, 0, 0}, {1, 0, 0}, {0, 0, 1}}, {3}, {0, 1, 5}));
}

TEST_CASE(sim, navmesh_height_and_levels) {
    // A flat quad, then a ramp rising 2 m over 4 m
    sim::NavMesh ramp;
    TEST_CHECK(ramp.init({{0, 0, 0}, {4000, 0, 0}, {4000, 0, 4000}, {0, 0, 4000}, {8000, 2000, 0}, {8000, 2000, 4000}}, {4, 4},
                         {0, 1, 2, 3, 1, 4, 5, 2}));
    sim::NavVert p;
    TEST_CHECK(ramp.locate({6.0f, 1.0f, 2.0f}, p) == 1 && p.y == 1000);

    // Two floors above each other, not connected
    sim::NavMesh levels;
    TEST_CHECK(levels.init({{0, 0, 0}, {4000, 0, 0}, {4000, 0, 4000}, {0, 0, 4000}, {0, 3000, 0}, {4000, 3000, 0}, {4000, 3000, 4000}, {0, 3000, 4000}},
                           {4, 4}, {0, 1, 2, 3, 4, 5, 6, 7}));
    TEST_CHECK(levels.locate({2.0f, 0.2f, 2.0f}, p) == 0);
    TEST_CHECK(levels.locate({2.0f, 3.1f, 2.0f}, p) == 1);
    TEST_CHECK(levels.locate({2.0f, 10.0f, 2.0f}, p) == sim::NavMesh::kNone);
    TEST_CHECK(levels.locate({5.2f, 0.0f, 2.0f}, p) == sim::NavMesh::kNone);           // beyond the snap distance
    TEST_CHECK(levels.locate({4.3f, 0.0f, 2.0f}, p) == 0 && p.x == 4000);              // snapped to the edge
    sim::NavMeshSearch search;
    Vec3 out[4];
    u32 n = 0;
    TEST_CHECK(sim::findNavPath(levels, search, {1.0f, 0.0f, 1.0f}, {1.0f, 3.0f, 1.0f}, out, 4, n) == sim::PathResult::None && n == 0);
}


// Diving: down to the bed and up again at the tuned speed, back to the surface by itself; a ragdoll swims, dives and floats when it is limp
TEST_CASE(sim, water_diving) {
    constexpr f32 kDt = 1.0f / 30.0f;
    const Vec3 gravity{0.0f, -20.0f, 0.0f};
    const sim::MoveTuning tuning;
    const sim::SwimTuning swim;
    scene::Scene s;
    scene::Entity& deep = s.add(scene::kTypeWater, "deep"); // surface 0, bed -8
    deep.position = {0.0f, -4.0f, 0.0f};
    deep.scale = {60.0f, 8.0f, 200.0f};
    const std::vector<sim::WaterVolume> water = sim::readWaterVolumes(s);
    struct Run {
        physics::PhysicsWorld w;
        sim::Mover movers[2]; // Kinematic, Ragdoll
        Vec3 p[2], v[2];
    };
    auto build = [&](Run& r, u32 threads) {
        r.w.init(128, threads);
        r.w.setGravity(gravity);
        physics::BodyDesc bed;
        bed.motion = physics::Motion::Static;
        bed.position = {0.0f, -8.5f, 0.0f};
        r.w.createBox({60.0f, 0.5f, 120.0f}, bed);
        for (u32 i = 0; i < 2; ++i) {
            sim::MoverShape shape;
            shape.position = {static_cast<f32>(i) * 4.0f, 0.5f, 0.0f};
            shape.group = i + 1;
            r.movers[i] = sim::createMover(r.w, i == 0 ? sim::MoveMode::Kinematic : sim::MoveMode::Ragdoll, shape, tuning);
            sim::senseMover(r.w, r.movers[i], tuning, r.p[i], r.v[i]);
        }
    };
    auto depth = [&](const Run& r, u32 i) { return sim::waterDepth(water, r.p[i] - Vec3{0.0f, r.movers[i].halfHeight, 0.0f}); };
    auto tick = [&](Run& r, f32 dive, f32 walk) {
        sim::MoveIntent intent;
        intent.wish = {0.0f, 0.0f, walk};
        intent.dive = dive;
        for (u32 i = 0; i < 2; ++i) {
            sim::move(r.w, r.movers[i], intent, tuning, 1.0f, gravity, kDt, depth(r, i), swim);
            sim::floatRagdoll(r.w, water, r.movers[i], kDt);
        }
        r.w.step(kDt, 2);
        for (u32 i = 0; i < 2; ++i) sim::senseMover(r.w, r.movers[i], tuning, r.p[i], r.v[i]);
    };
    Run a;
    build(a, 1);
    for (int t = 0; t < 150; ++t) tick(a, 0.0f, 0.0f);
    const f32 floating = swim.floatAt * 1.8f;
    for (u32 i = 0; i < 2; ++i) {
        TEST_CHECK(std::abs(depth(a, i) - floating) < 0.15f);
        TEST_CHECK(sim::swimming(a.movers[i], depth(a, i)) && !sim::underwater(a.movers[i], depth(a, i)));
    }
    for (int t = 0; t < 40; ++t) tick(a, 1.0f, 0.0f);
    for (u32 i = 0; i < 2; ++i) TEST_CHECK(sim::underwater(a.movers[i], depth(a, i)) && std::abs(a.v[i].y + swim.diveSpeed) < 0.4f);
    for (int t = 0; t < 90; ++t) tick(a, 1.0f, 0.0f); // on the bed
    for (u32 i = 0; i < 2; ++i) TEST_CHECK(a.p[i].y > -8.0f && depth(a, i) > 6.5f && std::abs(a.v[i].y) < 0.3f);
    for (int t = 0; t < 30; ++t) tick(a, 0.0f, 1.0f); // forward under water
    TEST_CHECK(a.p[0].z > 2.0f && a.p[1].z > 2.0f);
    for (int t = 0; t < 45; ++t) tick(a, -1.0f, 0.0f);
    for (u32 i = 0; i < 2; ++i) TEST_CHECK(a.p[i].y > -6.5f);
    f32 highest = -100.0f;
    for (int t = 0; t < 150; ++t) tick(a, -1.0f, 0.0f), highest = std::max({highest, a.p[0].y, a.p[1].y});
    for (u32 i = 0; i < 2; ++i) TEST_CHECK(std::abs(depth(a, i) - floating) < 0.15f); // "up" ends at the surface
    TEST_CHECK(highest < 0.2f);                                                       // and doesn't leap out of it

    // Knocked down in the water: it stays at the surface, limp, and the rest is the same with other threads after a restore
    physics::PhysicsSnapshot snap;
    a.w.save(snap);
    Run b;
    build(b, 4);
    b.w.clearBodies();
    std::vector<u8> bytes;
    snap.write(bytes);
    physics::PhysicsSnapshot received;
    TEST_CHECK(received.read(bytes.data(), bytes.size()) && b.w.restore(received));
    for (u32 i = 0; i < 2; ++i) b.movers[i] = a.movers[i], b.p[i] = a.p[i], b.v[i] = a.v[i];
    auto limp = [&](Run& r) {
        sim::knockRagdoll(r.w, r.movers[1], 200, {2.0f, 0.0f, 0.0f});
        for (int t = 0; t < 180; ++t) tick(r, 0.0f, 0.0f);
        Hasher h;
        r.w.hashState(h);
        return h.value;
    };
    const u64 first = limp(a);
    f32 lowest = 100.0f, top = -100.0f;
    for (const Vec3& part : a.movers[1].ragdoll.partPositions) lowest = std::min(lowest, part.y), top = std::max(top, part.y);
    TEST_CHECK(top > -0.5f && top < 0.4f && lowest > -1.6f);
    TEST_CHECK(limp(b) == first);
}

// A block of eight cubes: hits add up, it breaks into bodies in a fixed order, what lay on it falls, the pieces end and never exceed the cap
TEST_CASE(sim, fracture) {
    constexpr f32 kDt = 1.0f / 30.0f;
    const auto corners = [](f32 h) {
        std::vector<Vec3> c;
        for (int i = 0; i < 8; ++i) c.push_back({i & 1 ? h : -h, i & 2 ? h : -h, i & 4 ? h : -h});
        return c;
    };
    std::vector<sim::BreakShape> shapes(1);
    shapes[0].hull = corners(0.5f);
    for (const Vec3& c : corners(0.25f)) shapes[0].pieces.push_back({c, 0.125f, corners(0.25f)});
    struct Run {
        physics::PhysicsWorld w;
        sim::Pool<sim::Breakable> things;
        sim::Pool<sim::BreakPiece> pieces;
        physics::BodyId ball = physics::kInvalidBody, load = physics::kInvalidBody;
        u32 broken = 0;
        u32 most = 0;
    };
    sim::BreakTuning t;
    t.life = Ticks{60};
    t.maxPieces = 12;
    auto build = [&](Run& r, u32 threads) {
        r.w.init(256, threads);
        r.w.setGravity({0.0f, -10.0f, 0.0f});
        r.w.setContactEvents(2.0f, 16);
        physics::BodyDesc ground;
        ground.motion = physics::Motion::Static;
        ground.position = {0.0f, -0.5f, 0.0f};
        r.w.createBox({30.0f, 0.5f, 30.0f}, ground);
        r.things.init(3);
        r.pieces.init(sim::breakPieceCapacity(t));
        for (u32 i = 0; i < 3; ++i) { // 2 m blocks standing on the ground
            sim::Breakable b;
            b.entity = 10 + i;
            b.position = {static_cast<f32>(i) * 6.0f, 1.0f, 0.0f};
            b.scale = {2.0f, 2.0f, 2.0f};
            sim::createBreakable(r.w, r.things, b, shapes, t);
        }
        r.things.endTick();
        physics::BodyDesc d;
        d.position = {0.0f, 2.31f, 0.0f};
        r.load = r.w.createBox({0.3f, 0.3f, 0.3f}, d);
        d.position = {6.0f, 1.0f, -8.0f};
        r.ball = r.w.createSphere(0.4f, d);
    };
    auto run = [&](Run& r, u32 from, u32 to) {
        for (u32 tick = from; tick < to; ++tick) {
            if (tick == 60) r.w.setLinearVelocity(r.ball, {0.0f, 2.0f, 14.0f});
            if (tick == 90) sim::damageBreakable(*r.things.get({0, 1}), 100.0f, {0.0f, 1.0f, -1.0f});
            if (tick == 91) sim::damageBreakable(*r.things.get({2, 1}), 100.0f, {12.0f, 1.0f, -1.0f});
            r.w.step(kDt, 2);
            sim::hitBreakables(r.w, r.things, t);
            sim::stepBreakables(r.w, r.things, r.pieces, shapes, t, tick, [&](sim::Id<sim::Breakable>, const sim::Breakable&) { ++r.broken; });
            sim::senseBreakables(r.w, r.things, r.pieces);
            r.pieces.endTick([&](sim::BreakPiece& p) { r.w.destroy(p.body); });
            r.most = std::max(r.most, r.pieces.count());
        }
        Hasher h;
        r.w.hashState(h);
        r.pieces.hashState(h);
        for (auto [id, p] : r.pieces) h.add(p.position), h.add(p.piece);
        return h.value;
    };
    Run a;
    build(a, 1);
    run(a, 0, 60);
    TEST_CHECK(a.broken == 0 && std::abs(a.w.position(a.load).y - 2.3f) < 0.02f); // standing on it does no harm
    TEST_CHECK(!a.w.isActive(a.load));                                            // asleep by now
    run(a, 60, 89);
    TEST_CHECK(a.broken == 1 && a.things.get({1, 1})->broken && a.pieces.count() == 8); // the thrown ball
    for (auto [id, p] : a.pieces) TEST_CHECK(p.thing == 1 && std::abs(p.position.x - 6.0f) < 5.0f && p.position.y > 0.2f);
    TEST_CHECK(sim::pieceScale(*a.pieces.get({0, 1}), 89, 0.0f, 15) == 1.0f);
    physics::PhysicsSnapshot snap;
    a.w.save(snap);
    Run b;
    build(b, 4);
    b.things = a.things, b.pieces = a.pieces, b.broken = a.broken;
    TEST_CHECK(b.w.restore(snap));
    const u64 later = run(a, 89, 130);
    TEST_CHECK(a.broken == 3 && a.most <= sim::breakPieceCapacity(t) && a.pieces.count() <= t.maxPieces);
    TEST_CHECK(a.w.position(a.load).y < 1.9f); // woke up and fell
    TEST_CHECK(run(b, 89, 130) == later);
    run(a, 130, 200);
    TEST_CHECK(a.pieces.count() == 0 && a.w.bodyCount() == 3); // ground, load, ball
    sim::mendBreakable(a.w, *a.things.get({1, 1}), shapes[0], t, {6.0f, 1.0f, 0.0f}, {});
    TEST_CHECK(!a.things.get({1, 1})->broken && a.w.bodyCount() == 4);
}

} // namespace
