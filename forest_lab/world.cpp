#include "world.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
namespace fl {
RoadEdge::RoadEdge(const RoadNode& a,Vec3 h1,Vec3 h2,const RoadNode& b,float w)
 :from(a.id),to(b.id),controls{a.p,h1,h2,b.p},halfWidth(w/2) {
    for(int i=0;i<=64;++i){
        float t=i/64.f,u=1-t;
        Vec3 p=a.p*(u*u*u)+h1*(3*u*u*t)+h2*(3*u*t*t)+b.p*(t*t*t);
        arc.push_back(i?arc.back()+gap(samples.back(),p):0.f);
        samples.push_back(p);
    }
}
Vec3 RoadEdge::at(float s) const {
    if(s<=0)return samples.front();
    if(s>=length())return samples.back();
    auto i=std::upper_bound(arc.begin(),arc.end(),s)-arc.begin();
    return samples[i-1]+(samples[i]-samples[i-1])*((s-arc[i-1])/(arc[i]-arc[i-1]));
}
RoadGraph::RoadGraph():nodes{{
    {Place::West,point(-58,6),L"西部林缘"},{Place::Center,{},L"中央空地"},
    {Place::Cabin,point(36,-10),L"林中小屋"},{Place::Gate,point(-19,-24),L"农舍院门"},
    {Place::Farm,point(-29,-24),L"农舍庭院"},{Place::Meadow,point(15,32),L"南部草甸"}
}}{
    auto add=[&](Place a,Vec3 h1,Vec3 h2,Place b,float w){edges.emplace_back(node(a),h1,h2,node(b),w);};
    add(Place::West,point(-38,12),point(-15,-4),Place::Center,2.9f);
    add(Place::Center,point(12,4),point(20,-13),Place::Cabin,2.7f);
    add(Place::Center,point(-5,-7),point(-8,-24),Place::Gate,2.3f);
    add(Place::Gate,point(-22,-24),point(-25,-24),Place::Farm,2.1f);
    add(Place::Center,point(-1,10),point(12,20),Place::Meadow,2.2f);
}
float RoadGraph::distance(Vec3 p) const {
    float best=1e10f;
    for(const auto& e:edges)for(size_t i=1;i<e.samples.size();++i){
        Vec3 a=e.samples[i-1],d=e.samples[i]-a;
        Vec3 offset=xz(p)-a-d*std::clamp(dot(xz(p)-a,d)/dot(d,d),0.f,1.f);
        best=std::min(best,dot(offset,offset));
    }
    return std::sqrt(best);
}
const std::array<WorldMap::RimFace,8>& WorldMap::rim(){
    static const std::array<RimFace,8> faces{{
        {point(1,0),60},{point(-1,0),60},{point(0,1),59},{point(0,-1),60},
        {normalize(point(1,1)),70},{normalize(point(-1,1)),71},
        {normalize(point(-1,-1)),73},{normalize(point(1,-1)),69}
    }};
    return faces;
}
float WorldMap::rimDistance(Vec3 p){
    float d=-1000;for(const auto& face:rim())d=std::max(d,dot(face.outward,p)-face.distance);
    return d;
}
namespace {
// Heights at shared terrain vertices. The playable interior consists of gentle hills;
// the last four units rise into a visible, non-walkable rim.
float vertexHeight(float x,float z){
    auto hill=[&](float cx,float cz,float w,float amp){
        float u=(x-cx)/w,v=(z-cz)/w;
        return amp*std::exp(-u*u-v*v);
    };
    float rim=WorldMap::rimDistance(point(x,z));
    // Walk over the gravel approach; stop when the body's leading edge meets
    // the steep face. Vary the crest, never the collision/face alignment.
    float apron=.12f*std::clamp(rim+3.f,0.f,3.f);
    float ridge=(1.13f+.22f*std::sin(.22f*x+.18f*z))*std::clamp(rim,0.f,5.f);
    return std::max({hill(32,22,22,3.1f),hill(-39,31,19,2.8f),hill(5,-48,20,3.4f)})+apron+ridge;
}
}
float WorldMap::heightAt(float x,float z) {
    // Match the two rendered triangles, including along chunk seams.
    float a=std::floor(x),b=std::floor(z),u=x-a,v=z-b;
    float h=vertexHeight(a,b),k=vertexHeight(a+1,b+1);
    if(u>v)return h*(1-u)+vertexHeight(a+1,b)*(u-v)+k*v;
    return h*(1-v)+vertexHeight(a,b+1)*(v-u)+k*u;
}
int WorldMap::chunk(Vec3 p){
    auto index=[](float x){return std::clamp(int(std::floor((x+half)/chunkSize)),0,chunksAcross-1);};
    return index(p.z)*chunksAcross+index(p.x);
}
void WorldMap::place(Prop k,Vec3 p,float hx,float hz,float scale){
    instances.push_back({static_cast<int>(instances.size()),k,ground(p),hx,hz,scale});
}
WorldMap::WorldMap(unsigned seed){
    place(Prop::House,point(-36.5f,-29),4.5f,5);
    place(Prop::Cabin,point(38,-15.2f),3,3.1f);
    auto fence=[&](float x,float z,float hx,float hz){place(Prop::Fence,point(x,z),hx,hz);};
    fence(-45,-27,.13f,12);fence(-32,-39,13,.13f);fence(-32,-15,13,.13f);
    fence(-19,-33,.13f,6);fence(-19,-18.5f,.13f,3.5f);
    place(Prop::Crate,point(-30.6f,-31),.66f,.66f);place(Prop::Crate,point(-29.2f,-31.4f),.54f,.54f);
    for(Vec3 p:{point(2,-2.7f),point(-17.8f,-26.6f),point(34,-12),point(16.8f,30)})place(Prop::Sign,p,.13f,.13f);
    place(Prop::Lamp,point(-21,-26.8f),.14f,.14f);
    std::mt19937 rng(seed);auto unit=[&](){return float(rng()>>8)/16777216.f;};
    for(int i=0;i<730;++i){
        float x=unit()*120-60,z=unit()*120-60;
        Vec3 p=point(x,z);
        // Glades alternate with groves; meadow stays mostly open.
        float grove=.5f+.5f*std::sin(.13f*x+.07f*z)*std::cos(.14f*z);
        float density=x>17&&z<23?.85f:(z>10&&std::abs(x)<28?.045f:.30f);
        if(unit()>density*(.33f+.67f*grove)||gap(p,{})<7||roads.distance(p)<3.f||
           (x>-48&&x<-15&&z>-42&&z<-12)||(x>33&&x<43&&z>-21&&z<-9))continue;
        bool near=false;for(const auto& other:instances)if(gap(p,other.p)<3.3f){near=true;break;}
        if(near)continue;
        float s=.95f+1.05f*unit();float type=unit();
        if(type<.12f)place(Prop::Boulder,p,.62f*s,.62f*s,s);
        else place(type<.68f?Prop::Pine:Prop::Oak,p,.235f*s,.235f*s,s);
    }
    // A few hand-placed layers frame the opening behind and beside the actors.
    for(Vec3 p:{point(6,-8),point(-9,3.9f),point(-7,-12),point(10,7),point(2,-16)})
        if(roads.distance(p)>2.5f)place(Prop::Pine,p,.34f,.34f,1.44f);
    place(Prop::Hay,point(-40,-18.6f),1.4f,1.f);
    place(Prop::Hay,point(-37,-18.8f),1.25f,.85f);
    place(Prop::Cart,point(-29.5f,-20.5f),1.55f,.85f);
    // A timber clearing south-east of the cabin; collision and mesh share
    // the same footprint. Do not bury logs inside randomly placed trunks.
    int clearings=0;
    for(Vec3 p:{point(32,-4),point(43,4),point(22,6),point(27,-4),point(37,3),point(42,8),point(24,3)}){
        bool clear=roads.distance(p)>4;
        for(auto& o:instances)if(gap(p,o.p)<4.f)clear=false;
        if(clear){place(Prop::FallenLog,p,2.2f,.42f);place(Prop::Boulder,p+point(-1.3f,1.3f),.60f,.60f,.90f);if(++clearings==3)break;}
    }
    // Scree outcrops sit directly on and around the shared contour, rather
    // than forming a second hidden collision ring across the grass.
    for(int k=0;k<76;++k){
        float a=k*2*pi/76+.023f*std::sin(k*2.17f);
        Vec3 d=point(std::cos(a),std::sin(a));float edge=1000;
        for(auto f:rim())if(dot(d,f.outward)>.01f)edge=std::min(edge,f.distance/dot(d,f.outward));
        float s=1.05f+.55f*(1+std::sin(k*1.74f));
        Vec3 p=d*(edge+.64f*std::sin(k*2.1f));
        if(roads.distance(p)<3.2f)continue;
        place(Prop::Boulder,p,.65f*s,.65f*s,s);
        if(k%3!=0){Vec3 q=p+point(-d.z,d.x)*1.7f-d*.65f;
            place(Prop::Boulder,q,.40f*s,.40f*s,s*.65f);}
    }
}
}
