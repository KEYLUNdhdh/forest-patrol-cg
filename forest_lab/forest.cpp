#include "forest.hpp"
#include "buildings.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace fl {
namespace {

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
        if(narrow) {
            // Side shoots carry needles along the twig rather than a little
            // umbrella balanced on its endpoint. The main crown supplies the spire.
            const Vec3 fan=unitOr(cross(dir,{0,1,0}),{1,0,0});
            const Vec3 end=tip+dir*(.19f*length);
            leaf(m,start,end,fan,spread*.45f,leaves);
            for(float t:{.35f,.65f}){
                const Vec3 base=start+(tip-start)*t;
                for(float sign:{-1.f,1.f})
                    leaf(m,base,base+dir*(length*.40f)+fan*(sign*.24f*length)-Vec3{0,.07f*length,0},
                         fan,spread*.20f,leaves*(.90f+.15f*t));
            }
        }else crown(m, tip, spread, length, leaves, false, rng);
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
    const Color bark = (fir ? Color{0.32f, 0.30f, 0.255f} : Color{0.46f, 0.365f, 0.28f}) * rng.range(0.88f, 1.14f);
    const Color leaves = (fir ? Color{0.245f, 0.415f, 0.343f} : Color{0.42f, 0.55f, 0.33f}) * rng.range(0.86f, 1.10f);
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
    if(fir) {
        // Layered skirts make the evergreen silhouette legible between the
        // recursively generated twig tips. Irregular hems keep tiers distinct.
        const float phase=rng.range(0,2*pi);
        for(int tier=0;tier<5;++tier) {
            const float radius=(1.35f-.232f*tier)*scale;
            const float y=(1.23f+tier*.70f)*scale;
            const Color c=leaves*(.82f+.065f*tier);
            const Vec3 core=at+Vec3{0,y+.50f*scale,0};
            const Vec3 leader=core+Vec3{0,(tier==4?.91f:1.05f)*scale,0};
            const int count=9-tier/2;
            // Each bough has a lit spine, two sloping flanks and a drooping end.
            // Layer them with spaces in the hem instead of making a solid cone.
            for(int j=0;j<count;++j){
                const float angle=phase+tier*.72f+j*2*pi/count;
                Vec3 d=horizontal(angle),t={-d.z,0,d.x};
                const float reach=radius*rng.range(.86f,1.12f);
                const Vec3 tip=core+d*reach-Vec3{0,scale*rng.range(.35f,.59f),0};
                const Vec3 mid=core+d*(reach*.63f)+Vec3{0,scale*.13f,0};
                const Vec3 flank=core+d*(reach*.70f)-Vec3{0,scale*.19f,0};
                const float width=reach*(tier==4?.63f:.49f);
                const Vec3 l=flank+t*width,r=flank-t*width;
                const Color needles=c*rng.range(.94f,1.07f);
                m.tri(leader,l,mid,needles);m.tri(leader,mid,r,needles*1.08f);
                m.tri(mid,l,tip,needles*1.03f);m.tri(mid,tip,r,needles*1.09f);
                m.tri(core,tip,l,needles*.80f);m.tri(core,r,tip,needles*.82f);
            }
        }
    }
}

// Continuous low relief at the forest boundary. Each ring has its own
// undulating ridgeline and overlapping conifer silhouettes; no gameplay
// trees or camera obstacles are added outside the clearing.
void distantRidge(Mesh& m,float radius,float baseHeight,Color lower,Color upper,unsigned seed) {
    Rng rng(seed);
    constexpr int sections=96;
    // Mix small integer seeds before using their first RNG sample, so the two
    // ranges don't share the same valleys when seen from across the clearing.
    rng.next();rng.next();
    const float phase=rng.range(0,2*pi);
    auto height=[&](float a){return baseHeight+2.1f*std::sin(3*a+phase)+1.3f*std::cos(5*a-phase)+.65f*std::sin(9*a+phase)+.27f*std::cos(14*a+phase);};
    auto vertex=[&](float a,float y) {return horizontal(a)*radius+Vec3{0,y,0};};
    auto tri=[&](Vec3 a,Vec3 b,Vec3 c,Color ca,Color cb,Color cc) {
        for(auto v : {Vertex{a,{0,1,0},ca,0,0,-1},Vertex{b,{0,1,0},cb,0,0,-1},Vertex{c,{0,1,0},cc,0,0,-1}})m.vertices.push_back(v);
    };
    for(int i=0;i<sections;++i){
        const float a=2*pi*i/sections,b=2*pi*(i+1)/sections;
        auto foot=[&](float angle){
            return horizontal(angle)*(radius-7.f-2.5f*std::cos(4*angle+phase))+Vec3{0,-.48f,0};
        };
        auto slope=[&](float t,float u){
            const Vec3 crest=vertex(t,height(t));
            Vec3 v=foot(t)*(1-u)+crest*u;
            const float fold=std::sin(pi*u);
            v+=horizontal(t)*(fold*(1.8f*std::sin(6*t+phase)+1.1f*std::cos(11*t-phase)));
            v.y+=fold*(.67f*std::sin(5*t-phase)-.40f);
            return v;
        };
        auto tint=[&](float t,float u){
            const Color tone=lower*(1-u)+upper*u;
            return tone*(1+std::sin(pi*u)*(.048f*std::sin(6*t+phase)+.035f*std::cos(11*t-phase)));
        };
        for(int band=0;band<3;++band){
            float lo=band/3.f,hi=(band+1)/3.f;
            auto p=slope(a,lo),q=slope(b,lo),r=slope(a,hi),s=slope(b,hi);
            tri(p,r,q,tint(a,lo),tint(a,hi),tint(b,lo));tri(q,r,s,tint(b,lo),tint(a,hi),tint(b,hi));
        }
        const float thicket=.5f+.30f*std::sin(9*a+phase)+.20f*std::sin(17*a-2*phase);
        const int crowns=static_cast<int>(thicket*5+.4f);
        for(int j=0;j<crowns;++j) {
            const float t=a+(b-a)*(j+rng.range(.05f,.95f))/crowns;
            const float y=height(t)-.5f, h=rng.range(.85f,2.55f)*(.55f+.79f*thicket);
            const float w=h*rng.range(.205f,.355f)/radius;
            const Color tipColor=upper*rng.range(.96f,1.035f);
            for(int tier=0;tier<3;++tier){
                const float f=tier/3.f,half=w*(1-.80f*f);
                // The irregular outer flanks avoid repeating three identical triangles.
                const Vec3 apex=vertex(t+w*.12f,y+(.60f+.22f*tier)*h);
                tri(vertex(t-half,y+f*h),apex,vertex(t+half*.70f,y+(f+.10f)*h),upper,tipColor,upper);
                tri(vertex(t-half*.7f,y+(f+.09f)*h),apex,vertex(t+half,y+(f+.01f)*h),upper,tipColor,upper);
            }
        }
    }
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
    const Color color = Color{0.27f, 0.51f, 0.31f} * rng.range(0.88f, 1.08f);
    for (int i = 0; i < 6; ++i) {
        const Vec3 d=horizontal(yaw+i*2.f*pi/6), side={-d.z,0,d.x};
        const Vec3 dir=normalize(d+Vec3{0,rng.range(.46f,.78f),0});
        const float len=s*rng.range(.60f,1.08f);
        const Vec3 root=at+Vec3{0,.018f,0};
        fernFrond(m,root,dir,len,level,color);
        // Wide paired pinnae read as one frond in close-up. The original
        // recursive tip remains visible as a finer silhouette behind them.
        for(int k=0;k<5;++k){
            const float t=.10f+.16f*k;
            Vec3 base=root+dir*(len*t);
            const float spread=len*(.10f+.13f*std::sin(pi*t))*(1.f-.48f*t);
            for(float sign:{-1.f,1.f}){
                Vec3 end=base+side*(sign*spread)+d*(len*(.17f-.08f*t))+Vec3{0,.05f*len,0};
                Vec3 width=normalize(cross(end-base,{0,1,0}));
                leaf(m,base,end,width,spread*.22f,color*(.83f+.30f*t));
            }
        }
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


} // namespace

Chunks buildCountryside(const WorldMap& world,int depth){
    Chunks chunks;
    for(int id=0;id<64;++id){
        auto& chunk=chunks[id];auto& m=chunk.mesh;
        int x0=id%8*16-64,z0=id/8*16-64;
        auto ground=[&](float x,float z){return WorldMap::ground(point(x,z));};
        for(int z=z0;z<z0+16;++z)for(int x=x0;x<x0+16;++x){
            Color grass={.335f,.485f,.31f};
            if(z>10)grass+=Color{.065f,.048f,-.027f}*std::min(1.f,(z-10)/16.f);
            m.quad(ground(x,z),ground(x,z+1),ground(x+1,z+1),ground(x+1,z),grass);
        }
        applyWorldTexture(m,0,.65f);
        Rng rng(4917+id*391);
        for(int i=0;i<32;++i){
            float x=x0+rng.range(0,16),z=z0+rng.range(0,16);Vec3 p=ground(x,z);
            float dist=world.roads.distance(p);if(dist<1.8f)continue;
            bool garden=x>-32&&x<-22&&z>-38&&z<-27;
            bool house=false;
            for(const auto& o:world.instances)if(!o.round()&&std::abs(x-o.p.x)<o.hx+.35f&&std::abs(z-o.p.z)<o.hz+.35f){house=true;break;}
            if(house)continue;
            grass(m,p,rng.range(.14f,.35f),rng);
            for(int j=0;j<3;++j){float a=x+rng.range(-.43f,.43f),b=z+rng.range(-.43f,.43f);
                grass(m,ground(a,b),rng.range(.12f,.30f),rng);}
            if(i%8==0||garden){
                if(z>12||garden||dist<4)
                    flowerStem(m,p,{0,1,0},rng.range(.24f,.40f),std::min(depth,3),rng.range(0,6),
                        i%3?Color{.96f,.78f,.37f}:Color{.76f,.61f,.84f});
                else fern(m,p,rng.range(.44f,.77f),std::min(depth,3),rng);
            }
        }
    }
    for(const auto& e:world.roads.edges)for(float s=.9f;s<e.length()-.5f;s+=1.7f){
        Vec3 p=e.at(s),f=normalize(e.at(s+.1f)-p),side={-f.z,0,f.x};
        p=WorldMap::ground(p+side*(e.halfWidth*(std::sin(s*47)>0?.89f:-.87f)));
        addEllipsoid(chunks[WorldMap::chunk(p)].mesh,p+Vec3{0,.012f,0},{.068f,.026f,.043f},{.57f,.50f,.40f},5,3);
    }
    for(const auto& o:world.instances){
        auto& c=chunks[WorldMap::chunk(o.p)];auto& mesh=c.mesh;
        if(o.kind!=Prop::Pine&&o.kind!=Prop::Oak){drawProp(mesh,o);continue;}
        size_t first=mesh.vertices.size();
        int levels=world.roads.distance(o.p)>12?std::min(depth,3):depth;
        tree(mesh,o.p,o.scale,levels,o.kind==Prop::Pine,2026+o.id*719);
        Vec3 lo=o.p,hi=o.p;
        for(size_t i=first;i<mesh.vertices.size();++i){Vec3 v=mesh.vertices[i].pos;
            lo={std::min(lo.x,v.x),std::min(lo.y,v.y),std::min(lo.z,v.z)};
            hi={std::max(hi.x,v.x),std::max(hi.y,v.y),std::max(hi.z,v.z)};}
        c.trees.push_back({first,mesh.vertices.size(),lo,hi,o.id});
    }
    for(auto& c:chunks){
        c.lo=c.hi=c.mesh.vertices.front().pos;
        for(auto& v:c.mesh.vertices){Vec3 p=v.pos;
            c.lo={std::min(c.lo.x,p.x),std::min(c.lo.y,p.y),std::min(c.lo.z,p.z)};
            c.hi={std::max(c.hi.x,p.x),std::max(c.hi.y,p.y),std::max(c.hi.z,p.z)};}
    }
    return chunks;
}
Mesh buildHorizon(){
    Mesh m;
    for(int side=0;side<4;++side){
        auto rotate=[&](float x,float z,float y){return transformPoint(rotationY(side*pi*.5f),{x,y,z});};
        for(int x=-64;x<64;++x){
            Vec3 a=WorldMap::ground(rotate(float(x),64,0)),b=WorldMap::ground(rotate(float(x+1),64,0));
            m.quad(a,rotate(x*2.f,128,0),rotate((x+1)*2.f,128,0),b,{.34f,.46f,.36f});
        }
    }
    distantRidge(m,128.f,14.f,{.63f,.74f,.72f},{.54f,.68f,.71f},42);
    distantRidge(m,104.f,9.f,{.48f,.59f,.51f},{.40f,.55f,.50f},27);return m;
}
bool visible(const ForestChunk& c,const Mat4& vp){
    // Positive vertex of each AABB against the six clip planes.
    for(int axis=0;axis<3;++axis)for(float s:{1.f,-1.f}){
        float maxD=vp.m[15]+s*vp.m[12+axis];
        for(int k=0;k<3;++k){float a=vp.m[k*4+3]+s*vp.m[k*4+axis];
            Vec3 p=a>=0?c.hi:c.lo;maxD+=a*(k==0?p.x:k==1?p.y:p.z);}
        if(maxD<0)return false;
    }
    return true;
}
} // namespace fl
