#pragma once

#include "mealkit/core/Hash.h"
#include "mealkit/sim/NavGrid.h" // PathResult

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <queue>
#include <vector>

// AI pathfinding on a polygon navmesh stored in integer millimeters (docs/ROADMAP.md #16).
//   NavMesh:      convex polygons (3 to kMaxPolyVerts corners) over shared vertices, e.g. the polygon mesh Recast bakes in the editor.
//                 Every coordinate is a whole number of millimeters (x, z in the ground plane, y up), so nothing in the runtime
//                 depends on float rounding: the same mesh and the same query give the same path on every platform.
//   init():       validates (convex, range, indices), makes the winding the same for all polygons, links polygons that share an edge.
//   serialize():  little-endian bytes (what the editor bake writes into the project); deserialize() validates and rebuilds the links.
//   findNavPath(): A* over the polygons (integer costs, open list ordered by (cost, polygon number)), then a funnel pass pulls the
//                 route tight around corners. Same call shape as findPath() on a NavGrid. The only float steps are the meters <-> mm
//                 conversions at the edge of the API (a multiply and a floor, an IEEE-exact divide by 1000).
// Like NavGrid, the mesh is derived from content on every peer, so it isn't state: keep it next to the World and keep only paths in
// state. NavMeshSearch is scratch memory, also not state.
namespace mealkit::sim {

// A point in whole millimeters.
struct NavVert {
    i32 x = 0, y = 0, z = 0;
    bool operator==(const NavVert& o) const { return x == o.x && y == o.y && z == o.z; }
};

// Twice the signed area of triangle (a, b, c) seen in the ground plane: > 0 when c is on the inner side of a -> b of a
// polygon whose winding init() normalized. i64: coordinates are limited to kMaxCoord, so no product overflows.
inline i64 navCross(const NavVert& a, const NavVert& b, const NavVert& c) {
    return static_cast<i64>(b.x - a.x) * (c.z - a.z) - static_cast<i64>(b.z - a.z) * (c.x - a.x);
}

// Integer square root (floor).
inline u32 navIsqrt(u64 v) {
    u64 r = 0, bit = 1ull << 62;
    while (bit > v) bit >>= 2;
    while (bit != 0) {
        if (v >= r + bit) {
            v -= r + bit;
            r = (r >> 1) + bit;
        } else {
            r >>= 1;
        }
        bit >>= 2;
    }
    return static_cast<u32>(r);
}

inline i32 navToMm(f32 meters) { return static_cast<i32>(std::floor(meters * 1000.0f + 0.5f)); }
inline f32 navToMeters(i32 mm) { return static_cast<f32>(mm) / 1000.0f; }

struct NavMesh {
    static constexpr u32 kNone = 0xFFFFFFFFu;
    static constexpr u32 kMaxPolyVerts = 6;     // Recast's default maxVertsPerPoly
    static constexpr i32 kMaxCoord = 500000;    // |x|, |y|, |z| limit in mm (500 m): keeps every product below inside an i64
    static constexpr u32 kMaxVerts = 1u << 22;  // sanity limits for data read from a file
    static constexpr u32 kMaxPolys = 1u << 22;

    struct Poly {
        u32 first = 0, count = 0;                // corners: indices[first .. first + count)
        i32 minX = 0, maxX = 0, minZ = 0, maxZ = 0, minY = 0, maxY = 0;
        NavVert centre;                          // average of the corners (integer division)
    };

    std::vector<NavVert> verts;
    std::vector<u32> indices;                    // corner vertex numbers, polygon after polygon
    std::vector<u32> links;                      // per corner e: polygon across the edge (corner e -> e + 1), or kNone
    std::vector<Poly> polys;

    bool empty() const { return polys.empty(); }
    u32 polyCount() const { return static_cast<u32>(polys.size()); }
    const NavVert& corner(u32 poly, u32 e) const { return verts[indices[polys[poly].first + e % polys[poly].count]]; }
    u32 link(u32 poly, u32 e) const { return links[polys[poly].first + e]; }

    // Takes the polygons as counts[i] corners each from indices (concatenated). Polygons wound the other way are reversed. Returns false
    // (and leaves the mesh empty) on a bad index, a coordinate beyond kMaxCoord, a polygon that is not convex or has no area.
    bool init(std::vector<NavVert> vertices, const std::vector<u8>& counts, std::vector<u32> cornerIndices) {
        *this = NavMesh{};
        verts = std::move(vertices);
        indices = std::move(cornerIndices);
        if (!build(counts)) {
            *this = NavMesh{};
            return false;
        }
        return true;
    }

    // Height of polygon p at (x, z), which must be inside it (edges included). False if no fan triangle holds the point.
    bool heightAt(u32 p, i32 x, i32 z, i32& y) const {
        const Poly& q = polys[p];
        const NavVert pt{x, 0, z};
        const NavVert& a = verts[indices[q.first]];
        for (u32 i = 1; i + 1 < q.count; ++i) {
            const NavVert& b = verts[indices[q.first + i]];
            const NavVert& c = verts[indices[q.first + i + 1]];
            const i64 area = navCross(a, b, c);
            if (area <= 0) continue;
            const i64 wa = navCross(pt, b, c), wb = navCross(a, pt, c), wc = navCross(a, b, pt);
            if (wa < 0 || wb < 0 || wc < 0) continue;
            y = static_cast<i32>((wa * a.y + wb * b.y + wc * c.y) / area);
            return true;
        }
        return false;
    }

    bool contains(u32 p, i32 x, i32 z) const {
        const Poly& q = polys[p];
        if (x < q.minX || x > q.maxX || z < q.minZ || z > q.maxZ) return false;
        const NavVert pt{x, 0, z};
        for (u32 e = 0; e < q.count; ++e) {
            if (navCross(corner(p, e), corner(p, e + 1), pt) < 0) return false;
        }
        return true;
    }

    // Closest point of the polygon's boundary to (x, z) in the ground plane; returns the squared distance in mm (y interpolated on the edge).
    i64 closestOnBoundary(u32 p, i32 x, i32 z, NavVert& out) const {
        const Poly& q = polys[p];
        i64 best = -1;
        for (u32 e = 0; e < q.count; ++e) {
            const NavVert& a = corner(p, e);
            const NavVert& b = corner(p, e + 1);
            const i64 abx = b.x - a.x, abz = b.z - a.z, apx = x - a.x, apz = z - a.z;
            const i64 len2 = abx * abx + abz * abz;
            const i64 dot = apx * abx + apz * abz;
            NavVert c = a;
            if (len2 > 0 && dot > 0) {
                if (dot >= len2) {
                    c = b;
                } else {
                    c.x = a.x + static_cast<i32>(abx * dot / len2);
                    c.z = a.z + static_cast<i32>(abz * dot / len2);
                    c.y = a.y + static_cast<i32>((static_cast<i64>(b.y) - a.y) * dot / len2);
                }
            }
            const i64 dx = c.x - x, dz = c.z - z;
            const i64 d2 = dx * dx + dz * dz;
            if (best < 0 || d2 < best) {
                best = d2;
                out = c;
            }
        }
        return best;
    }

    // The polygon under a feet position whose floor is within reach (m) of the feet's height (closest floor; on a tie the lower
    // polygon number). If none holds the point, the nearest polygon within snap (m) in the ground plane, and pos is moved onto its
    // boundary. kNone if nothing is near. pos receives the point on the mesh.
    u32 locate(Vec3 feet, NavVert& pos, f32 reach = 1.0f, f32 snap = 0.5f) const {
        const NavVert p{navToMm(feet.x), navToMm(feet.y), navToMm(feet.z)};
        if (std::abs(p.x) > kMaxCoord || std::abs(p.y) > kMaxCoord || std::abs(p.z) > kMaxCoord) return kNone;
        const i32 reachMm = navToMm(reach), snapMm = navToMm(snap);
        u32 best = kNone;
        i32 bestDy = 0;
        for (u32 i = 0; i < polyCount(); ++i) {
            i32 y;
            if (!contains(i, p.x, p.z) || !heightAt(i, p.x, p.z, y)) continue;
            const i32 dy = std::abs(y - p.y);
            if (dy > reachMm) continue;
            if (best == kNone || dy < bestDy) {
                best = i;
                bestDy = dy;
                pos = {p.x, y, p.z};
            }
        }
        if (best != kNone || snapMm <= 0) return best;
        const i64 limit = static_cast<i64>(snapMm) * snapMm;
        i64 bestD2 = 0;
        for (u32 i = 0; i < polyCount(); ++i) {
            const Poly& q = polys[i];
            if (p.x < q.minX - snapMm || p.x > q.maxX + snapMm || p.z < q.minZ - snapMm || p.z > q.maxZ + snapMm) continue;
            if (p.y < q.minY - reachMm || p.y > q.maxY + reachMm) continue;
            NavVert c;
            const i64 d2 = closestOnBoundary(i, p.x, p.z, c);
            if (d2 > limit || (best != kNone && d2 >= bestD2)) continue;
            best = i;
            bestD2 = d2;
            pos = c;
        }
        return best;
    }

    void hash(Hasher& hasher) const {
        hasher.add(static_cast<u32>(verts.size()));
        hasher.add(static_cast<u32>(polys.size()));
        for (const NavVert& v : verts) {
            hasher.add(v.x);
            hasher.add(v.y);
            hasher.add(v.z);
        }
        for (const Poly& q : polys) hasher.add(q.count);
        for (u32 i : indices) hasher.add(i);
    }

    // Bytes: "MKNM", version, vertex count, polygon count, corner count, then vertices (x y z, i32), corner counts (u8), corners (u32).
    // Little-endian on every platform.
    std::vector<u8> serialize() const {
        std::vector<u8> out;
        out.reserve(20 + verts.size() * 12 + polys.size() + indices.size() * 4);
        put32(out, kMagic);
        put32(out, kVersion);
        put32(out, static_cast<u32>(verts.size()));
        put32(out, static_cast<u32>(polys.size()));
        put32(out, static_cast<u32>(indices.size()));
        for (const NavVert& v : verts) {
            put32(out, static_cast<u32>(v.x));
            put32(out, static_cast<u32>(v.y));
            put32(out, static_cast<u32>(v.z));
        }
        for (const Poly& q : polys) out.push_back(static_cast<u8>(q.count));
        for (u32 i : indices) put32(out, i);
        return out;
    }

    // Reads serialize()'s bytes. False (mesh left empty) on any size, version or content problem; never reads past size.
    bool deserialize(const u8* data, size_t size) {
        *this = NavMesh{};
        size_t at = 0;
        u32 magic, version, nv, np, ni;
        if (!get32(data, size, at, magic) || !get32(data, size, at, version) || !get32(data, size, at, nv) || !get32(data, size, at, np) ||
            !get32(data, size, at, ni) || magic != kMagic || version != kVersion || nv > kMaxVerts || np > kMaxPolys ||
            ni > np * kMaxPolyVerts)
            return false;
        const size_t need = static_cast<size_t>(nv) * 12 + np + static_cast<size_t>(ni) * 4;
        if (size - at != need) return false;
        std::vector<NavVert> vs(nv);
        for (NavVert& v : vs) {
            u32 x, y, z;
            get32(data, size, at, x);
            get32(data, size, at, y);
            get32(data, size, at, z);
            v = {static_cast<i32>(x), static_cast<i32>(y), static_cast<i32>(z)};
        }
        std::vector<u8> counts(data + at, data + at + np);
        at += np;
        std::vector<u32> idx(ni);
        for (u32& i : idx) get32(data, size, at, i);
        return init(std::move(vs), counts, std::move(idx));
    }

private:
    static constexpr u32 kMagic = 0x4D4E4B4Du; // "MKNM" as little-endian bytes
    static constexpr u32 kVersion = 1;

    static void put32(std::vector<u8>& out, u32 v) {
        for (u32 s = 0; s < 32; s += 8) out.push_back(static_cast<u8>(v >> s));
    }
    static bool get32(const u8* data, size_t size, size_t& at, u32& v) {
        if (size - at < 4 || at > size) return false;
        v = static_cast<u32>(data[at]) | static_cast<u32>(data[at + 1]) << 8 | static_cast<u32>(data[at + 2]) << 16 |
            static_cast<u32>(data[at + 3]) << 24;
        at += 4;
        return true;
    }

    bool build(const std::vector<u8>& counts) {
        for (const NavVert& v : verts) {
            if (std::abs(v.x) > kMaxCoord || std::abs(v.y) > kMaxCoord || std::abs(v.z) > kMaxCoord) return false;
        }
        size_t total = 0;
        for (u8 c : counts) {
            if (c < 3 || c > kMaxPolyVerts) return false;
            total += c;
        }
        if (total != indices.size() || counts.size() > kMaxPolys) return false;
        for (u32 i : indices) {
            if (i >= verts.size()) return false;
        }
        polys.resize(counts.size());
        u32 first = 0;
        for (size_t p = 0; p < counts.size(); ++p) {
            Poly& q = polys[p];
            q.first = first;
            q.count = counts[p];
            first += q.count;
            u32* ix = indices.data() + q.first;
            i64 area = 0; // twice the signed area, shoelace from the first corner
            for (u32 i = 1; i + 1 < q.count; ++i) area += navCross(verts[ix[0]], verts[ix[i]], verts[ix[i + 1]]);
            if (area < 0) std::reverse(ix, ix + q.count);
            else if (area == 0) return false;
            i64 sx = 0, sy = 0, sz = 0;
            q.minX = q.maxX = verts[ix[0]].x;
            q.minY = q.maxY = verts[ix[0]].y;
            q.minZ = q.maxZ = verts[ix[0]].z;
            for (u32 e = 0; e < q.count; ++e) {
                const NavVert& a = verts[ix[e]];
                if (navCross(a, verts[ix[(e + 1) % q.count]], verts[ix[(e + 2) % q.count]]) < 0) return false; // reflex corner
                sx += a.x;
                sy += a.y;
                sz += a.z;
                q.minX = std::min(q.minX, a.x), q.maxX = std::max(q.maxX, a.x);
                q.minY = std::min(q.minY, a.y), q.maxY = std::max(q.maxY, a.y);
                q.minZ = std::min(q.minZ, a.z), q.maxZ = std::max(q.maxZ, a.z);
            }
            q.centre = {static_cast<i32>(sx / q.count), static_cast<i32>(sy / q.count), static_cast<i32>(sz / q.count)};
        }
        // Links: an undirected edge used by exactly two different polygons, once in each direction
        struct EdgeUse {
            u32 lo, hi, poly, corner;
            bool forward;
        };
        std::vector<EdgeUse> uses;
        uses.reserve(indices.size());
        for (u32 p = 0; p < polyCount(); ++p) {
            for (u32 e = 0; e < polys[p].count; ++e) {
                const u32 a = indices[polys[p].first + e], b = indices[polys[p].first + (e + 1) % polys[p].count];
                uses.push_back({std::min(a, b), std::max(a, b), p, e, a < b});
            }
        }
        std::sort(uses.begin(), uses.end(), [](const EdgeUse& l, const EdgeUse& r) {
            if (l.lo != r.lo) return l.lo < r.lo;
            if (l.hi != r.hi) return l.hi < r.hi;
            if (l.poly != r.poly) return l.poly < r.poly;
            return l.corner < r.corner;
        });
        links.assign(indices.size(), kNone);
        for (size_t i = 0; i < uses.size();) {
            size_t j = i + 1;
            while (j < uses.size() && uses[j].lo == uses[i].lo && uses[j].hi == uses[i].hi) ++j;
            if (j - i == 2 && uses[i].poly != uses[i + 1].poly && uses[i].forward != uses[i + 1].forward) {
                links[polys[uses[i].poly].first + uses[i].corner] = uses[i + 1].poly;
                links[polys[uses[i + 1].poly].first + uses[i + 1].corner] = uses[i].poly;
            }
            i = j;
        }
        return true;
    }
};

// Scratch memory for findNavPath (reused; not state, results don't depend on what was in it)
struct NavMeshSearch {
    std::vector<u32> cost, parent, stamp, closed;
    std::vector<NavVert> entry;           // per polygon: where the best route so far enters it (midpoint of the shared edge)
    std::vector<u32> corridor;            // polygons from the start to the end of the route
    std::vector<NavVert> left, right;     // portals
    u32 run = 0;
};

inline u32 navDist(const NavVert& a, const NavVert& b) {
    const i64 dx = a.x - b.x, dy = a.y - b.y, dz = a.z - b.z;
    return navIsqrt(static_cast<u64>(dx * dx + dy * dy + dz * dz));
}

// A* from a feet position to another over the polygons, then the shortest route through that corridor (funnel algorithm).
// Writes up to maxPoints waypoints (start excluded; each a corner the route turns at, and the end) into out.
// reach / snap: see NavMesh::locate (the goal gets four times the snap, like the grid's wider ring search).
// maxExpand limits the work per search (polygons taken from the open list). Partial: limit hit or goal unreachable -> route toward the
// reachable polygon closest to the goal, ending at its centre.
inline PathResult findNavPath(const NavMesh& m, NavMeshSearch& s, Vec3 fromFeet, Vec3 toFeet, Vec3* out, u32 maxPoints, u32& count,
                              u32 maxExpand = 4096, f32 reach = 1.0f, f32 snap = 0.5f) {
    count = 0;
    NavVert startPos, goalPos;
    const u32 start = m.locate(fromFeet, startPos, reach, snap);
    if (start == NavMesh::kNone) return PathResult::None;
    const u32 goal = m.locate(toFeet, goalPos, reach, snap * 4.0f);
    const u32 total = m.polyCount();
    if (s.stamp.size() != total) {
        s.cost.assign(total, 0);
        s.parent.assign(total, 0);
        s.stamp.assign(total, 0);
        s.closed.assign(total, 0);
        s.entry.assign(total, NavVert{});
        s.run = 0;
    }
    if (++s.run == 0) {
        std::fill(s.stamp.begin(), s.stamp.end(), 0u);
        std::fill(s.closed.begin(), s.closed.end(), 0u);
        s.run = 1;
    }
    const u32 run = s.run;
    const NavVert target = goal == NavMesh::kNone ? NavVert{navToMm(toFeet.x), navToMm(toFeet.y), navToMm(toFeet.z)} : goalPos;
    auto heuristic = [&](u32 n) -> u32 { return goal == NavMesh::kNone ? 0u : navDist(s.entry[n], target); };

    std::priority_queue<u64, std::vector<u64>, std::greater<u64>> open; // (estimated total << 32) | polygon number
    s.stamp[start] = run;
    s.cost[start] = 0;
    s.parent[start] = start;
    s.entry[start] = startPos;
    open.push(static_cast<u64>(heuristic(start)) << 32 | start);
    u32 best = start, bestH = heuristic(start), expanded = 0;
    bool reached = false;
    while (!open.empty() && expanded < maxExpand) {
        const u64 top = open.top();
        open.pop();
        const u32 n = static_cast<u32>(top & 0xFFFFFFFFu);
        const u32 f = static_cast<u32>(top >> 32);
        if (s.closed[n] == run || f != s.cost[n] + heuristic(n)) continue; // done already, or a stale entry
        s.closed[n] = run;
        ++expanded;
        if (n == goal) {
            best = n;
            reached = true;
            break;
        }
        const u32 h = heuristic(n);
        if (h < bestH) {
            best = n;
            bestH = h;
        }
        const NavMesh::Poly& q = m.polys[n];
        for (u32 e = 0; e < q.count; ++e) {
            const u32 k = m.link(n, e);
            if (k == NavMesh::kNone || s.closed[k] == run) continue;
            const NavVert& a = m.corner(n, e);
            const NavVert& b = m.corner(n, e + 1);
            const NavVert mid{(a.x + b.x) / 2, (a.y + b.y) / 2, (a.z + b.z) / 2};
            const u32 c = s.cost[n] + navDist(s.entry[n], mid);
            if (s.stamp[k] == run && c >= s.cost[k]) continue;
            s.stamp[k] = run;
            s.cost[k] = c;
            s.parent[k] = n;
            s.entry[k] = mid;
            open.push(static_cast<u64>(c + heuristic(k)) << 32 | k);
        }
    }
    if (!reached && best == start && goal != start) return PathResult::None;

    // Corridor, start to end
    s.corridor.clear();
    for (u32 n = best;; n = s.parent[n]) {
        s.corridor.push_back(n);
        if (n == start) break;
    }
    std::reverse(s.corridor.begin(), s.corridor.end());
    const NavVert endPos = reached ? goalPos : m.polys[best].centre;

    // Portals between consecutive polygons. Polygons are wound so that the inner side of corner e -> e + 1 is on the positive side of
    // navCross, which makes corner e the right end of the edge and corner e + 1 the left end for someone walking out through it.
    s.left.assign(1, startPos);
    s.right.assign(1, startPos);
    for (size_t i = 0; i + 1 < s.corridor.size(); ++i) {
        const u32 a = s.corridor[i], b = s.corridor[i + 1];
        u32 e = 0;
        while (e < m.polys[a].count && m.link(a, e) != b) ++e;
        s.right.push_back(m.corner(a, e));
        s.left.push_back(m.corner(a, e + 1));
    }
    s.left.push_back(endPos);
    s.right.push_back(endPos);

    // Funnel (simple stupid funnel algorithm) on integer points; navCross() < 0 where the usual float version tests > 0, and so on.
    const size_t n = s.left.size();
    NavVert apex = startPos, l = startPos, r = startPos;
    size_t apexIdx = 0, leftIdx = 0, rightIdx = 0;
    auto emit = [&](const NavVert& p) {
        if (count >= maxPoints) return;
        if (count > 0 && navToMm(out[count - 1].x) == p.x && navToMm(out[count - 1].y) == p.y && navToMm(out[count - 1].z) == p.z) return;
        out[count++] = {navToMeters(p.x), navToMeters(p.y), navToMeters(p.z)};
    };
    const auto sameXZ = [](const NavVert& a, const NavVert& b) { return a.x == b.x && a.z == b.z; };
    size_t guard = n * n + 16;
    for (size_t i = 1; i < n && guard-- > 0; ++i) {
        const NavVert& nl = s.left[i];
        const NavVert& nr = s.right[i];
        if (navCross(apex, r, nr) >= 0) { // the right side tightens
            if (sameXZ(apex, r) || navCross(apex, l, nr) < 0) {
                r = nr;
                rightIdx = i;
            } else { // crossed the left side: the left end is a corner of the route
                emit(l);
                apex = l;
                apexIdx = leftIdx;
                l = r = apex;
                leftIdx = rightIdx = apexIdx;
                i = apexIdx;
                continue;
            }
        }
        if (navCross(apex, l, nl) <= 0) { // the left side tightens
            if (sameXZ(apex, l) || navCross(apex, r, nl) > 0) {
                l = nl;
                leftIdx = i;
            } else {
                emit(r);
                apex = r;
                apexIdx = rightIdx;
                l = r = apex;
                leftIdx = rightIdx = apexIdx;
                i = apexIdx;
                continue;
            }
        }
    }
    emit(endPos);
    return reached ? PathResult::Found : PathResult::Partial;
}

} // namespace mealkit::sim
