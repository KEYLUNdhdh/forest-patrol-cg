#pragma once
#include "geometry.hpp"
#include <array>
#include <cstdint>
#include <vector>

namespace fl {
inline Vec3 xz(Vec3 p){return {p.x,0,p.z};}
inline Vec3 point(float x,float z){return {x,0,z};}
inline float gap(Vec3 a,Vec3 b){return length(xz(a-b));}

enum class Place { West, Center, Cabin, Gate, Farm, Meadow };
struct RoadNode { Place id; Vec3 p; const wchar_t* name; };
struct RoadEdge {
    Place from,to;
    std::array<Vec3,4> controls;
    std::vector<Vec3> samples;
    std::vector<float> arc;
    float halfWidth;
    RoadEdge(const RoadNode&,Vec3 h1,Vec3 h2,const RoadNode&,float width);
    float length() const {return arc.back();}
    Vec3 at(float metres) const; // Open edge: clamp, never wrap.
};
struct RoadGraph {
    std::array<RoadNode,6> nodes;
    std::vector<RoadEdge> edges;
    RoadGraph();
    const RoadNode& node(Place p) const {return nodes[static_cast<int>(p)];}
    float distance(Vec3 p) const;
};
enum class Prop { House, Cabin, Fence, Crate, Pine, Oak, Boulder, Sign, Lamp, FallenLog, Hay, Cart };
struct Instance {
    int id;
    Prop kind;
    Vec3 p;             // ground anchor
    float hx,hz,scale; // half footprint, or trunk/rock radius for round props
    bool round() const {return kind==Prop::Pine||kind==Prop::Oak||kind==Prop::Boulder||kind==Prop::Sign||kind==Prop::Lamp;}
};
struct WorldMap {
    static constexpr int half=64, chunkSize=16, chunksAcross=8;
    RoadGraph roads;
    std::vector<Instance> instances;
    Vec3 robotSpawn=point(0,0),rabbitSpawn=point(-3.1f,-3.7f);
    explicit WorldMap(unsigned seed=2026);
    struct RimFace {Vec3 outward;float distance;};
    static const std::array<RimFace,8>& rim();
    static float rimDistance(Vec3 p); // negative inside, zero at the foot of the rock face
    static float heightAt(float x,float z);
    static Vec3 ground(Vec3 p){p.y=heightAt(p.x,p.z);return p;}
    static int chunk(Vec3 p);
    void place(Prop,Vec3,float hx,float hz,float scale=1);
};
}
