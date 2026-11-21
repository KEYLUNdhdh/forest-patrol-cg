#pragma once
#include "world.hpp"
namespace fl {
struct TreeRange {std::size_t first,last;Vec3 min,max;int id=-1;};
struct ForestChunk {Mesh mesh;std::vector<TreeRange> trees,propCasters;Vec3 lo{},hi{};};
using Chunks=std::array<ForestChunk,64>;
struct GroundShade {
    static constexpr int tile=256,side=tile*WorldMap::chunksAcross,halfExtent=WorldMap::half;
    std::vector<unsigned char> rg; // shadow and road coverage, shared seamless atlas
};
Chunks buildCountryside(const WorldMap&,int depth);
GroundShade bakeGround(const WorldMap&,const Chunks&);
Mesh buildHorizon();
Mesh buildFringe();
bool visible(const ForestChunk&,const Mat4& vp);
}
