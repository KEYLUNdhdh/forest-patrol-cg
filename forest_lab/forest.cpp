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
    const Color firs[]={{.14f,.44f,.35f},{.20f,.49f,.40f},{.19f,.41f,.39f}};
    const Color broad[]={{.39f,.66f,.23f},{.61f,.72f,.24f},{.85f,.56f,.20f},{.35f,.62f,.28f}};
    const Color leaves=(fir?firs[seed%3]:broad[(seed/5)%4])*rng.range(.91f,1.07f);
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
    if(!fir){
        // Rounded crown masses keep the oak silhouette distinct from a spruce.
        for(int i=0;i<4;++i){
            Vec3 d=horizontal(i*2.39996f+.003f*(seed%1000));
            Vec3 mid=at+d*(i==3?0.f:.82f*scale)+Vec3{0,(i==3?3.60f:2.93f)*scale,0};
            addEllipsoid(m,mid,{1.17f*scale,.97f*scale,1.15f*scale},leaves*(.90f+.055f*i),7,4);
        }
    }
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
    auto height=[&](float a){
        float peaks=std::pow(1.f-std::abs(std::sin(3.5f*a+phase)),2.f);
        return baseHeight*(.72f+.70f*peaks)+3.4f*std::sin(3*a+phase)+2.5f*std::cos(5*a-phase)+1.6f*std::sin(9*a+phase);
    };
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

float sat(float t){return std::clamp(t,0.f,1.f);}
Color mixTint(Color a,Color b,float t){return a+(b-a)*sat(t);}
Color landTint(float x,float z){
    float drift=.5f+.5f*std::sin(.19f*x+.13f*z+1.5f*std::sin(.16f*z));
    Color c=mixTint({.32f,.58f,.24f},{.52f,.68f,.29f},drift);
    float forest=sat((x-9)/16)*sat((24-z)/14);
    c=mixTint(c,mixTint({.18f,.44f,.32f},{.33f,.55f,.32f},drift),forest);
    float south=sat((z-8)/16)*sat((54-std::abs(x-10))/20);
    c=mixTint(c,mixTint({.46f,.69f,.30f},{.70f,.76f,.37f},drift),south);
    float rim=WorldMap::rimDistance(point(x,z));
    float scree=sat((rim+3.4f+.36f*std::sin(.65f*x+.41f*z))/3.4f);
    Color face=mixTint({.43f,.46f,.49f},{.67f,.62f,.52f},drift);
    // Rock shows on the steep face; the high shelf supports patchy sage and
    // heather again instead of turning every square metre beyond it grey.
    face=mixTint(face,mixTint({.31f,.51f,.37f},{.54f,.58f,.40f},drift),sat((rim-2.4f)/3.5f));
    return mixTint(c,face,scree);
}
// Small field flowers use folded petals instead of spheres; cluster colour
// and spacing matter more at a distance than extra triangles per bloom.
void wildflower(Mesh& m,Vec3 p,float h,Color ink,bool spike,float angle){
    Vec3 head=p+Vec3{.07f*h,h,.11f*h},side=horizontal(angle),up{0,1,0};
    Color leafTint{.23f,.48f,.17f};
    m.tri(p+side*.022f,p-side*.022f,head,leafTint);
    m.tri(p+up*(h*.26f),p+side*(h*.36f)+up*(h*.54f),p+side*.06f+up*(h*.31f),leafTint);
    if(spike){
        for(int j=0;j<3;++j){Vec3 a=head-up*(h*.40f)+up*(j*h*.16f);float r=h*(.20f-.04f*j);
            for(int k=0;k<5;++k)m.tri(a+horizontal(k*2*pi/5+angle)*r,a+up*h*.24f,
                a+horizontal((k+1)*2*pi/5+angle)*r,ink*(.87f+.06f*j));}
    }else{
        for(int k=0;k<6;++k){
            Vec3 d=horizontal(k*pi/3+angle),t=point(-d.z,d.x);
            Vec3 l=head+d*(h*.19f)+t*h*.11f,r=head+d*(h*.19f)-t*h*.11f;
            m.quad(head,l,head+d*h*.32f+up*h*.07f,r,ink);
        }
        m.tri(head+side*.045f,head+up*.062f,head-side*.045f,{1,.70f,.14f});
    }
}
void plantDrifts(Chunks& chunks,const WorldMap& world){
    const Color inks[]={{.96f,.29f,.26f},{1,.83f,.29f},{.995f,.94f,.79f},{.62f,.40f,.86f},{.39f,.58f,.94f}};
    Rng rng(0x6a31d);
    auto patch=[&](Vec3 center,float rx,float rz,int count,int dye,bool spike){
        for(int i=0;i<count;++i){
            float t=rng.range(0,2*pi),r=std::sqrt(rng.range(0,1));
            Vec3 p=WorldMap::ground(center+point(rx*r*std::cos(t),rz*r*std::sin(t)));
            if(world.roads.distance(p)<1.78f)continue;
            auto& m=chunks[WorldMap::chunk(p)].mesh;
            wildflower(m,p,rng.range(.31f,.65f),inks[dye]*rng.range(.92f,1.04f),spike,t);
        }
    };
    // Planted rows in the courtyard, wild drifts along the meadow contours.
    for(int j=0;j<4;++j)patch(point(-26.5f,-35+j*1.14f),4.2f,.39f,48,j,j==3);
    // Stepping stones meet the actual inspection node and the east-facing door.
    Vec3 start=world.roads.node(Place::Farm).p,end=point(-31.5f,-29);
    for(int i=0;i<=10;++i){
        float t=i/10.f;Vec3 p=WorldMap::ground(start*(1-t)+end*t+point(.22f*std::sin(i*2.f),0));
        addEllipsoid(chunks[WorldMap::chunk(p)].mesh,p+Vec3{0,.026f,0},
            {.48f+.05f*(i%3),.052f,.36f},{.62f,.61f,.51f},7,3);
    }
    for(int j=0;j<2;++j){
        Vec3 p=WorldMap::ground(point(-26.5f,-35+j*2.29f+.54f));
        auto& bed=chunks[WorldMap::chunk(p)].mesh;
        addBox(bed,p+Vec3{0,.025f,0},{8.5f,.055f,2.2f},{.41f,.31f,.19f});
        for(float side:{-1.f,1.f}){
            addBox(bed,p+Vec3{0,.068f,side*1.1f},{8.5f,.11f,.11f},{.62f,.48f,.30f});
            addBox(bed,p+Vec3{side*4.2f,.068f,0},{.11f,.11f,2.2f},{.62f,.48f,.30f});
        }
    }
    for(int j=0;j<75;++j){
        float x=rng.range(-18,38),z=rng.range(15,48)+2.f*std::sin(.17f*x);
        int dye=(j/3)%5;patch(point(x,z),rng.range(2.0f,4.0f),rng.range(.9f,1.8f),25,dye,dye>=3);
    }
    for(auto& edge:world.roads.edges)for(float s=1.6f;s<edge.length()-1;s+=5.1f){
        Vec3 p=edge.at(s),d=normalize(edge.at(s+.2f)-p);
        int dye=int(rng.next()%5);
        patch(p+point(-d.z,d.x)*(rng.next()%2?2.65f:-2.65f),1.3f,1.1f,17,dye,dye>=3);
    }
    // Golden grain beside the north and west fences; furrows read at map scale.
    for(auto origin:{point(-43,-47),point(-56,-34)}){
        for(int row=0;row<9;++row){
            Vec3 a=origin+point(row*.86f,0),b=a+point(0,6),side=point(.32f,0),lift{0,.025f,0};
            auto& soil=chunks[WorldMap::chunk(a)].mesh;
            soil.quad(WorldMap::ground(a-side)+lift,WorldMap::ground(b-side)+lift,
                      WorldMap::ground(b+side)+lift,WorldMap::ground(a+side)+lift,{.52f,.38f,.20f});
            for(int j=0;j<24;++j){
                Vec3 p=WorldMap::ground(a+point(rng.range(-.21f,.21f),j*.25f));
                wildflower(soil,p,rng.range(.57f,.90f),mixTint({.92f,.61f,.17f},{1.f,.85f,.39f},rng.range(0,1)),true,rng.range(0,6));
            }
        }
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
            auto first=m.vertices.size();
            m.quad(ground(x,z),ground(x,z+1),ground(x+1,z+1),ground(x+1,z),{});
            for(size_t k=first;k<m.vertices.size();++k){auto& v=m.vertices[k];v.color=landTint(v.pos.x,v.pos.z);}
        }
        applyWorldTexture(m,0,.65f);
        Rng rng(4917+id*391);
        for(int i=0;i<32;++i){
            float x=x0+rng.range(0,16),z=z0+rng.range(0,16);Vec3 p=ground(x,z);
            if(WorldMap::rimDistance(p)>-.25f)continue;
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
    plantDrifts(chunks,world);
    for(const auto& e:world.roads.edges)for(float s=.9f;s<e.length()-.5f;s+=1.7f){
        Vec3 p=e.at(s),f=normalize(e.at(s+.1f)-p),side={-f.z,0,f.x};
        p=WorldMap::ground(p+side*(e.halfWidth*(std::sin(s*47)>0?.89f:-.87f)));
        addEllipsoid(chunks[WorldMap::chunk(p)].mesh,p+Vec3{0,.012f,0},{.068f,.026f,.043f},{.57f,.50f,.40f},5,3);
    }
    for(const auto& o:world.instances){
        auto& c=chunks[WorldMap::chunk(o.p)];auto& mesh=c.mesh;
        size_t first=mesh.vertices.size();
        bool canopy=o.kind==Prop::Pine||o.kind==Prop::Oak;
        if(canopy){
            int levels=world.roads.distance(o.p)>12?std::min(depth,3):depth;
            tree(mesh,o.p,o.scale,levels,o.kind==Prop::Pine,2026+o.id*719);
        }else drawProp(mesh,o);
        Vec3 lo=o.p,hi=o.p;
        for(size_t i=first;i<mesh.vertices.size();++i){Vec3 v=mesh.vertices[i].pos;
            lo={std::min(lo.x,v.x),std::min(lo.y,v.y),std::min(lo.z,v.z)};
            hi={std::max(hi.x,v.x),std::max(hi.y,v.y),std::max(hi.z,v.z)};}
        (canopy?c.trees:c.propCasters).push_back({first,mesh.vertices.size(),lo,hi,o.id});
    }
    for(auto& c:chunks){
        c.lo=c.hi=c.mesh.vertices.front().pos;
        for(auto& v:c.mesh.vertices){Vec3 p=v.pos;
            c.lo={std::min(c.lo.x,p.x),std::min(c.lo.y,p.y),std::min(c.lo.z,p.z)};
            c.hi={std::max(c.hi.x,p.x),std::max(c.hi.y,p.y),std::max(c.hi.z,p.z)};}
    }
    return chunks;
}
Mesh buildFringe(){
    Mesh m;
    Rng rng(0x57466);
    for(int side=0;side<4;++side){
        auto edge=[&](float x){switch(side){case 0:return point(x,64);case 1:return point(64,-x);
            case 2:return point(-x,-64);default:return point(-64,x);}};
        auto skirt=[&](float x,float t){
            Vec3 start=WorldMap::ground(edge(x));float a=std::atan2(start.z,start.x);
            Vec3 end=normalize(xz(start))*(99.f+3.6f*std::sin(5*a)+2.8f*std::cos(9*a));
            end.y=1.1f+1.7f*std::sin(4*a)+1.2f*std::cos(7*a);
            return start*(1-t)+end*t+Vec3{0,5.f*std::sin(pi*t)*(.8f+.46f*std::sin(11*a)),0};
        };
        for(int x=-64;x<64;++x){
            for(int band=0;band<5;++band){
                float t=band*.2f,u=(band+1)*.2f;
                auto a=skirt(x,t),b=skirt(x,u),c=skirt(x+1,u),d=skirt(x+1,t);
                auto tone=[&](Vec3 p,float f){return mixTint(landTint(p.x,p.z),
                    mixTint({.26f,.47f,.41f},{.38f,.56f,.47f},.5f+.5f*std::cos(.29f*p.x+.37f*p.z)),f*1.5f);};
                auto first=m.vertices.size();m.quad(a,b,c,d,{});
                for(size_t k=first;k<m.vertices.size();++k){auto& v=m.vertices[k];v.color=tone(v.pos,(gap(v.pos,a)<.001f||gap(v.pos,d)<.001f)?t:u);}
                applyWorldTexture(m,first,.65f);
            }
            if(rng.range(0,1)<.48f){
                auto root=skirt(x,rng.range(.23f,.90f));float h=rng.range(2.3f,5.9f);
                for(int tier=0;tier<3;++tier)for(int k=0;k<6;++k){
                    auto base=root+Vec3{0,h*(.08f+tier*.22f),0};float w=h*(.23f-tier*.048f);
                    m.tri(base+horizontal(k*pi/3)*w,base+Vec3{0,h*.48f,0},base+horizontal((k+1)*pi/3)*w,
                        Color{.17f,.39f,.33f}*(.92f+.07f*tier+.045f*(k%3)));
                }
            }
        }
    }
    return m;
}
Mesh buildHorizon(){
    Mesh m;
    distantRidge(m,132.f,21.f,{.49f,.70f,.77f},{.40f,.67f,.80f},42);
    distantRidge(m,105.f,13.f,{.37f,.57f,.61f},{.29f,.52f,.58f},27);return m;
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
