#include "forest.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace fl {
namespace {

constexpr float extent = 24.0f;
constexpr Color warmDirt{0.49f, 0.345f, 0.215f};

struct Rng {
    std::uint32_t state;

    explicit Rng(std::uint32_t seed) : state(seed ? seed : 0x9E3779B9u) {}

    std::uint32_t next() {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        return state;
    }

    float range(float low, float high) {
        return low + (high - low) * static_cast<float>(next() >> 8) / 16777216.0f;
    }
};

Vec3 flat(Vec3 v) { return {v.x, 0, v.z}; }
float norm2(Vec3 v) { return dot(v, v); }
Vec3 unitOr(Vec3 v, Vec3 fallback) { return norm2(v) > 1e-8f ? normalize(v) : fallback; }
Vec3 horizontal(float yaw) { return {std::cos(yaw), 0.0f, std::sin(yaw)}; }

float pathDistance2(Vec3 p, const std::vector<Vec3>& path) {
    float distance = std::numeric_limits<float>::infinity();
    for (std::size_t i = 0; i < path.size(); ++i) {
        const Vec3 a = flat(path[i]);
        const Vec3 ab = flat(path[(i + 1) % path.size()]) - a;
        const float len2 = norm2(ab);
        const float u = len2 > 1e-8f ? std::clamp(dot(flat(p) - a, ab) / len2, 0.0f, 1.0f) : 0.0f;
        distance = std::min(distance, norm2(flat(p) - (a + ab * u)));
    }
    return distance;
}

// A shaded, tapered branch connecting two arbitrary positions. The azimuth
// basis is local to the branch, so a tilted segment gets a round cross-section.
void branchTube(Mesh& m, Vec3 root, Vec3 tip, float r0, float r1, Color bark, int sides) {
    const Vec3 v = unitOr(tip - root, {0, 1, 0});
    const Vec3 ref = std::abs(v.y) > 0.85f ? Vec3{1, 0, 0} : Vec3{0, 1, 0};
    const Vec3 u = normalize(cross(v, ref));
    const Vec3 w = cross(v, u);
    for (int i = 0; i < sides; ++i) {
        const float t0 = 2 * pi * static_cast<float>(i) / sides;
        const float t1 = 2 * pi * static_cast<float>(i + 1) / sides;
        const Vec3 d0 = u * std::cos(t0) + w * std::sin(t0);
        const Vec3 d1 = u * std::cos(t1) + w * std::sin(t1);
        const Color hue = bark * ((i % 3 == 1) ? 1.14f : 1.0f);
        m.quad(root + d0 * r0, root + d1 * r0, tip + d1 * r1, tip + d0 * r1, hue);
        // Hide the exposed top at leafless branch endpoints.
        m.tri(tip, tip + d0 * r1, tip + d1 * r1, hue);
    }
}

void leaf(Mesh& m, Vec3 base, Vec3 tip, Vec3 side, float width, Color color) {
    const Vec3 mid = base + (tip - base) * 0.54f;
    Vec3 upward = unitOr(cross(side, tip - base), {0, 1, 0});
    if (upward.y < 0) {
        upward = upward * -1;
        side = side * -1;
    }
    const Vec3 crest = mid + upward * (width * 0.22f);
    const Vec3 a = mid + side * width;
    const Vec3 b = mid - side * width;
    // A flattened solid, so leaves remain visible from below with face culling.
    m.tri(base, a, crest, color);
    m.tri(a, tip, crest, color);
    m.tri(tip, b, crest, color * 0.91f);
    m.tri(b, base, crest, color * 0.91f);
    m.tri(base, tip, a, color * 0.78f);
    m.tri(base, b, tip, color * 0.78f);
}

void applyWorldTexture(Mesh& m, std::size_t first, float repeats) {
    for (std::size_t i = first; i < m.vertices.size(); ++i) {
        Vertex& v = m.vertices[i];
        v.u = v.pos.x * repeats;
        v.v = v.pos.z * repeats;
        v.textured = 1.0f;
    }
}

void grassTile(Mesh& m, float x, float z, float width, Color color) {
    const std::size_t first = m.vertices.size();
    m.quad({x, 0, z}, {x, 0, z + width}, {x + width, 0, z + width}, {x + width, 0, z}, color);
    applyWorldTexture(m, first, 0.65f);
}

void trail(Mesh& m, const std::vector<Vec3>& path) {
    if (path.size() < 3) return;
    struct Rings { Vec3 edgeL, dirtL, dirtR, edgeR; };
    std::vector<Rings> points;
    points.reserve(path.size());
    for (std::size_t i = 0; i < path.size(); ++i) {
        const Vec3 p = flat(path[i]);
        const Vec3 previous = flat(path[(i + path.size() - 1) % path.size()]);
        const Vec3 next = flat(path[(i + 1) % path.size()]);
        const Vec3 along = unitOr(next - previous, {1, 0, 0});
        const Vec3 left = {-along.z, 0, along.x};
        const float taper = 1.0f + 0.07f * std::sin(p.x * 1.7f) * std::cos(p.z * 1.4f);
        const Vec3 center = p + Vec3{0, 0.013f, 0};
        points.push_back({center + left * (1.48f * taper), center + left * (1.23f * taper),
                          center - left * (1.23f * taper), center - left * (1.48f * taper)});
    }
    const auto first = m.vertices.size();
    for (std::size_t i = 0; i < points.size(); ++i) {
        const auto& a = points[i];
        const auto& b = points[(i + 1) % points.size()];
        const float tint = 1.0f + 0.019f * std::sin(a.dirtL.x * 1.3f + a.dirtL.z * 0.85f);
        m.quad(a.dirtR, a.dirtL, b.dirtL, b.dirtR, warmDirt * tint);
        const Color edge = {0.395f, 0.32f, 0.205f};
        m.quad(a.dirtL, a.edgeL, b.edgeL, b.dirtL, edge);
        m.quad(a.edgeR, a.dirtR, b.dirtR, b.edgeR, edge);
    }
    applyWorldTexture(m, first, 1.3f);
}

void crown(Mesh& m, Vec3 tip, float width, float length, Color green, bool narrow, Rng& rng) {
    const float x = rng.range(-0.12f, 0.12f) * width;
    const float z = rng.range(-0.12f, 0.12f) * width;
    addEllipsoid(m, tip + Vec3{x, 0.18f * length, z},
                 {width, length * (narrow ? 0.8f : 0.58f), width * rng.range(0.78f, 1.06f)},
                 green * rng.range(0.87f, 1.12f), 7, 4);
}

void treeBranch(Mesh& m, Vec3 start, Vec3 dir, float length, float radius, int level,
                Color bark, Color leaves, bool narrow, bool leader, std::uint32_t seed) {
    Rng rng(seed);
    const Vec3 tip = start + dir * length;
    branchTube(m, start, tip, radius, radius * 0.53f, bark, leader ? 7 : 5);
    if (level <= 1) {
        const float spread = length * (leader ? 0.54f : 0.77f);
        crown(m, tip, spread, length, leaves, narrow, rng);
        return;
    }
    const float yaw = rng.range(0.0f, 2.0f * pi);
    const std::uint32_t mainSeed = rng.next();
    const Vec3 stem = normalize(dir * (leader ? 0.8f : 1.1f) + Vec3{0, 0.4f, 0});
    const float continuation = leader ? 0.62f : 0.61f;
    treeBranch(m, tip, stem, length * continuation, radius * 0.54f, level - 1,
               bark * 1.045f, leaves, narrow, leader, mainSeed);

    const int sideCount = leader ? 3 : 2;
    for (int i = 0; i < sideCount; ++i) {
        const float azimuth = yaw + i * (2.0f * pi / sideCount) + rng.range(-0.21f, 0.21f);
        const Vec3 radial = horizontal(azimuth);
        const Vec3 childDir = normalize(dir * 0.42f + radial * (leader ? 0.99f : 0.63f) + Vec3{0, narrow ? 0.48f : 0.67f, 0});
        const Vec3 fork = start + dir * (length * (leader ? 0.55f + i * 0.13f : 0.82f));
        const float childLength = length * rng.range(leader ? 0.56f : 0.50f, leader ? 0.79f : 0.68f);
        const float shade = rng.range(0.91f, 1.09f);
        const std::uint32_t childSeed = rng.next();
        treeBranch(m, fork, childDir, childLength, radius * (leader ? 0.37f : 0.56f), level - 1,
                   bark * 1.05f, leaves * shade, narrow, false, childSeed);
    }
}

void tree(Mesh& m, Vec3 at, float scale, int level, bool fir, std::uint32_t seed) {
    Rng rng(seed);
    const Color bark = (fir ? Color{0.31f, 0.234f, 0.172f} : Color{0.392f, 0.285f, 0.193f}) * rng.range(0.88f, 1.14f);
    const Color leaves = (fir ? Color{0.20f, 0.37f, 0.255f} : Color{0.32f, 0.50f, 0.225f}) * rng.range(0.86f, 1.10f);
    const Vec3 up = normalize({rng.range(-0.045f, 0.045f), 1.0f, rng.range(-0.045f, 0.045f)});
    const Vec3 fork = at + up * ((fir ? 1.01f : 0.86f) * scale);
    branchTube(m, at, fork, 0.235f * scale, 0.137f * scale, bark, 8);
    // Roots and crown are kept separate: its branches remain readable when
    // switching depths, instead of disappearing inside a single giant canopy.
    for (int i = 0; i < 4; ++i) {
        const Vec3 delta = horizontal(i * pi * 0.5f + rng.range(-0.26f, 0.26f));
        branchTube(m, at + Vec3{0, 0.11f * scale, 0}, at + delta * rng.range(0.33f, 0.63f) * scale,
                   0.095f * scale, 0.018f * scale, bark, 5);
    }
    treeBranch(m, fork, up, (fir ? 1.72f : 1.52f) * scale, 0.137f * scale, level, bark, leaves, fir, true, rng.next());
}

void fernFrond(Mesh& m, Vec3 start, Vec3 dir, float length, int level, Color green) {
    const Vec3 tip = start + dir * length;
    const Vec3 side = unitOr(cross({0, 1, 0}, dir), {1, 0, 0});
    if (level <= 1) {
        leaf(m, start, tip, side, length * 0.21f, green);
        return;
    }
    const Vec3 joint = start + dir * (length * 0.57f);
    branchTube(m, start, joint, length * 0.022f, length * 0.013f, green * 0.76f, 4);
    fernFrond(m, joint, normalize(dir + Vec3{0, -0.15f, 0}), length * 0.52f, level - 1, green * 1.04f);
    fernFrond(m, joint, normalize(dir + side * 0.87f), length * 0.45f, level - 1, green);
    fernFrond(m, joint, normalize(dir - side * 0.87f), length * 0.45f, level - 1, green * 0.94f);
}

void fern(Mesh& m, Vec3 at, float s, int level, Rng& rng) {
    const float yaw = rng.range(0, 2 * pi);
    const Color color = Color{0.32f, 0.57f, 0.235f} * rng.range(0.82f, 1.15f);
    for (int i = 0; i < 5; ++i) {
        const Vec3 dir = normalize(horizontal(yaw + i * (2.0f * pi / 5)) + Vec3{0, rng.range(0.54f, 0.98f), 0});
        fernFrond(m, at + Vec3{0, 0.025f, 0}, dir, s * rng.range(0.65f, 1.1f), level, color);
    }
}

void bloom(Mesh& m, Vec3 center, Vec3 axis, float radius, Color color) {
    const Vec3 u = unitOr(cross({1, 0, 0}, axis), {0, 0, 1});
    const Vec3 v = cross(axis, u);
    for (int i = 0; i < 5; ++i) {
        const float angle = (2.0f * pi / 5.0f) * i;
        const Vec3 d = u * std::cos(angle) + v * std::sin(angle);
        leaf(m, center, center + (d + axis * 0.32f) * radius, unitOr(cross(d, axis), v), radius * 0.39f, color);
    }
    addEllipsoid(m, center + axis * (radius * 0.11f), {radius * 0.24f, radius * 0.24f, radius * 0.24f},
                 {0.98f, 0.71f, 0.22f}, 5, 3);
}

void flowerStem(Mesh& m, Vec3 start, Vec3 dir, float length, int level, float yaw, Color petals) {
    constexpr Color stemColor{0.285f, 0.46f, 0.195f};
    const Vec3 end = start + dir * length;
    branchTube(m, start, end, length * 0.034f, length * 0.021f, stemColor, 4);
    const Vec3 leafDir = horizontal(yaw);
    leaf(m, start + dir * (length * 0.45f), start + (dir * 0.74f + leafDir * 0.42f) * length,
         unitOr(cross(dir, leafDir), {0, 0, 1}), length * 0.1f, stemColor * 1.1f);
    if (level <= 1) {
        bloom(m, end, dir, length * 0.48f, petals);
        return;
    }
    const Vec3 branch = normalize(dir * 0.89f + leafDir * 0.66f);
    flowerStem(m, end, normalize(dir + Vec3{0, 0.23f, 0}), length * 0.70f, level - 1, yaw + 1.7f, petals);
    flowerStem(m, start + dir * (length * 0.80f), branch, length * 0.61f, level - 1, yaw - 2.0f, petals * 0.92f);
}

void grass(Mesh& m, Vec3 at, float height, Rng& rng) {
    const float yaw = rng.range(0, 2 * pi);
    const Color color = Color{0.37f, 0.53f, 0.208f} * rng.range(0.75f, 1.18f);
    for (int i = 0; i < 4; ++i) {
        const Vec3 d = horizontal(yaw + i * 1.7f);
        const Vec3 side = {-d.z, 0, d.x};
        const Vec3 tip = at + Vec3{0, height * rng.range(0.55f, 1.13f), 0} + d * (height * 0.6f);
        leaf(m, at + d * 0.025f, tip, side, height * 0.10f, color);
    }
}

std::vector<Vec3> canonicalPath(const std::vector<Vec3>& input) {
    std::vector<Vec3> result;
    result.reserve(input.size());
    for (Vec3 p : input) {
        if (result.empty() || norm2(flat(p - result.back())) > 1e-8f) result.push_back(flat(p));
    }
    if (result.size() > 1 && norm2(result.front() - result.back()) <= 1e-8f) result.pop_back();
    return result;
}

} // namespace

Vec3 clearCamera(const Mesh& mesh,const std::vector<TreeRange>& ranges,Vec3 target,Vec3 eye) {
    const Vec3 ray=eye-target;
    const float distance=length(ray);
    if(distance<0.1f)return eye;
    const Vec3 dir=ray/distance;
    float hit=distance;
    const auto intersects=[&](const TreeRange& r) {
        float near=0,far=hit;
        const auto axis=[&](float p,float d,float lo,float hi) {
            if(std::abs(d)<1e-6f)return p>=lo&&p<=hi;
            float a=(lo-p)/d,b=(hi-p)/d;
            if(a>b)std::swap(a,b);
            near=std::max(near,a);far=std::min(far,b);
            return near<=far;
        };
        return axis(target.x,dir.x,r.min.x,r.max.x)&&axis(target.y,dir.y,r.min.y,r.max.y)
            &&axis(target.z,dir.z,r.min.z,r.max.z);
    };
    for(const auto& range:ranges) {
        if(!intersects(range))continue;
        for(auto i=range.first;i<range.last;i+=3) {
            const Vec3 a=mesh.vertices[i].pos,b=mesh.vertices[i+1].pos,c=mesh.vertices[i+2].pos;
            const Vec3 ab=b-a,ac=c-a,p=cross(dir,ac);
            const float det=dot(ab,p);
            if(std::abs(det)<1e-6f)continue;
            const Vec3 s=target-a,q=cross(s,ab);
            const float u=dot(s,p)/det,v=dot(dir,q)/det,t=dot(ac,q)/det;
            if(u>=0&&v>=0&&u+v<=1&&t>0.01f&&t<hit)hit=t;
        }
    }
    return hit<distance?target+dir*std::max(0.35f,hit-0.42f):eye;
}

Mesh buildForest(const std::vector<Vec3>& closedPath, int depth, unsigned seed, std::vector<TreeRange>* treeRanges) {
    Mesh m;
    if(treeRanges)treeRanges->clear();
    const int levels = std::clamp(depth, 1, 4);
    const auto path = canonicalPath(closedPath);
    Rng rng(seed);
    constexpr int tiles = 32;
    constexpr float width = 2 * extent / tiles;
    const Color moss = {0.305f, 0.455f, 0.215f};
    for (int z = 0; z < tiles; ++z) {
        for (int x = 0; x < tiles; ++x) {
            const float mix = 1 + 0.038f * std::sin(x * 0.83f + z * 0.24f) * std::sin(z * 0.54f);
            grassTile(m, -extent + x * width, -extent + z * width, width, moss * mix);
        }
    }
    trail(m, path);

    const Vec3 opening = path.empty() ? Vec3{-7.0f, 0, -4.8f} : path.front();
    const Vec3 forward = path.size() > 1 ? unitOr(path[1] - opening, {1, 0, 0}) : Vec3{1, 0, 0};
    const Vec3 lateral = {-forward.z, 0, forward.x};
    std::vector<Vec3> trunks;
    auto putTree = [&](Vec3 p, float scale, bool fir) {
        const float trunkClearance = 2.0f + scale * 0.62f;
        const float d2 = pathDistance2(p, path);
        if (d2 < trunkClearance * trunkClearance) return false;
        for (Vec3 trunk : trunks) if (norm2(p - trunk) < 6.25f) return false;
        // The walking loop is the focus. Keep distant crowns at up to three
        // levels, while specimens near the trail show all selected levels.
        const int detail = d2 > 12.0f * 12.0f ? std::min(levels, 3) : levels;
        const std::size_t first=m.vertices.size();
        tree(m, p, scale, detail, fir, rng.next());
        if(treeRanges&&m.vertices.size()>first) {
            Vec3 lo=m.vertices[first].pos,hi=lo;
            for(std::size_t i=first+1;i<m.vertices.size();++i) {
                const auto v=m.vertices[i].pos;
                lo={std::min(lo.x,v.x),std::min(lo.y,v.y),std::min(lo.z,v.z)};
                hi={std::max(hi.x,v.x),std::max(hi.y,v.y),std::max(hi.z,v.z)};
            }
            treeRanges->push_back({first,m.vertices.size(),lo,hi});
        }
        trunks.push_back(p);
        return true;
    };

    // Two recognizable trees stand on opposite sides of the opening view.
    // Channel-shaped empty space keeps the camera, robot and rabbit in view.
    putTree(opening + forward * 2.85f + lateral * 3.85f, 1.28f, false);
    putTree(opening + forward * 5.30f - lateral * 3.15f, 1.39f, true);
    for (int attempts = 0; attempts < 800 && trunks.size() < 49; ++attempts) {
        const float x = rng.range(-21.5f, 21.5f);
        const float z = rng.range(-21.5f, 21.5f);
        const Vec3 p{x, 0, z};
        const Vec3 rel = p - opening;
        if (dot(rel, forward) > -7.0f && dot(rel, forward) < 1.15f && dot(rel, lateral) < 0.45f && dot(rel, lateral) > -6.3f) continue;
        if (norm2(rel) < 12.25f) continue;
        const float scale = rng.range(0.85f, 1.65f);
        const bool fir = rng.next() % 3 != 0;
        putTree(p, scale, fir);
    }

    auto putPlant = [&](Vec3 p, int kind, float factor) {
        const float d2 = pathDistance2(p, path);
        if (d2 < 1.58f * 1.58f) return;
        for (Vec3 trunk : trunks) if (norm2(p - trunk) < 0.25f) return;
        const int detail = d2 > 8.0f * 8.0f ? std::min(levels, 2) : levels;
        if (kind == 0) fern(m, p, factor * 0.70f, detail, rng);
        else if (kind == 1) {
            constexpr Color blooms[] = {{0.95f, 0.76f, 0.32f}, {0.68f, 0.43f, 0.74f}, {0.94f, 0.88f, 0.76f}, {0.91f, 0.42f, 0.31f}};
            const Color petals = blooms[rng.next() % 4];
            // Preserve the surrounding plant locations when changing depth.
            const float yaw = rng.range(0, 2 * pi);
            flowerStem(m, p, normalize({0.14f, 1, -0.14f}), factor * 0.40f, detail, yaw, petals);
        } else if (kind == 2) {
            addEllipsoid(m, p + Vec3{0, factor * 0.075f, 0}, {factor * 0.31f, factor * 0.22f, factor * 0.22f},
                         Color{0.386f, 0.398f, 0.343f} * rng.range(0.83f, 1.13f), 7, 4);
        } else grass(m, p, factor * 0.245f, rng);
    };

    // Accent clusters follow the trail shoulders rather than its centre.
    const auto stride = std::max<std::size_t>(1, path.size() / 22);
    for (std::size_t i = 0; i < path.size(); i += stride) {
        const Vec3 tangent = unitOr(path[(i + 1) % path.size()] - path[(i + path.size() - 1) % path.size()], forward);
        const Vec3 left{-tangent.z, 0, tangent.x};
        const Vec3 p = path[i];
        for (float sign : {-1.0f, 1.0f}) {
            const Vec3 outward = left * sign;
            const float fernOffset = rng.range(1.98f, 2.58f);
            const float fernScale = rng.range(0.75f, 1.3f);
            putPlant(p + outward * fernOffset, 0, fernScale);
            const int flowers = static_cast<int>(rng.next() % 4) + 1;
            for (int j = 0; j < flowers; ++j) {
                const float away = rng.range(1.80f, 2.36f);
                const float across = rng.range(-0.74f, 0.74f);
                const float flowerScale = rng.range(0.63f, 1.05f);
                putPlant(p + outward * away + tangent * across, 1, flowerScale);
            }
            const float away = rng.range(1.74f, 2.15f);
            const float across = rng.range(0.66f, 1.38f);
            const float rockScale = rng.range(0.69f, 1.19f);
            putPlant(p + outward * away + tangent * across, 2, rockScale);
        }
    }

    for (int i = 0; i < 760; ++i) {
        const Vec3 p{rng.range(-extent + 1, extent - 1), 0, rng.range(-extent + 1, extent - 1)};
        const float factor = rng.range(0.66f, 1.32f);
        const int kind = i % 17 == 0 ? 0 : (i % 11 == 0 ? 1 : 3);
        putPlant(p, kind, factor);
    }

    return m;
}

} // namespace fl
