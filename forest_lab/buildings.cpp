#include "buildings.hpp"
#include <algorithm>
namespace fl {
void drawProp(Mesh& m,const Instance& o){
    auto box=[&](float x,float y,float z,float w,float h,float d,Color c){addBox(m,o.p+Vec3{x,y,z},{w,h,d},c);};
    const Color timber{.32f,.215f,.14f},oak{.55f,.369f,.205f},trim{.78f,.64f,.41f},
                stone{.47f,.48f,.43f},glass{.32f,.55f,.57f};
    if(o.kind==Prop::House||o.kind==Prop::Cabin){
        bool farm=o.kind==Prop::House;float x=o.hx,z=o.hz,h=farm?3.25f:2.65f;
        auto wall=farm?Color{.79f,.66f,.44f}:Color{.53f,.35f,.215f};
        box(0,.22f,0,2*x,.68f,2*z,stone);box(0,(h+.48f)/2,0,2*x,h-.48f,2*z,wall);
        for(float s:{-1.f,1.f})for(float t:{-1.f,1.f})box(s*(x-.09f),h*.52f,t*(z-.09f),.24f,h,.24f,timber);
        for(float y:{.52f,h-.12f})box(0,y,0,2*x+.12f,.16f,2*z+.12f,timber);
        float top=h+(farm?2.3f:1.75f);
        auto V=[&](float a,float b,float c){return o.p+Vec3{a,b,c};};
        Color roof=farm?Color{.51f,.245f,.146f}:Color{.245f,.345f,.31f};
        for(float s:{-1.f,1.f}){
            m.tri(V(-x,h,s*z),V(x,h,s*z),V(0,top,s*z),wall);
            m.quad(V(0,top+.13f,-z-.55f),V(s*(x+.52f),h-.13f,-z-.55f),V(s*(x+.52f),h-.13f,z+.55f),V(0,top+.13f,z+.55f),roof*(1.f+s*.08f));
            box(s*(x+.48f),h-.16f,0,.13f,.20f,2*z+1.1f,timber);
            for(float k:{-.53f,.50f}){
                box(s*(x+.03f),1.82f,k*z,.13f,1.3f,1.52f,trim);
                box(s*(x+.11f),1.83f,k*z,.06f,1.02f,1.22f,glass);
                box(s*(x+.15f),1.83f,k*z,.05f,1.02f,.09f,timber);
                box(s*(x+.15f),1.83f,k*z,.05f,.08f,1.22f,timber);
            }
            for(float u:{-.52f,.52f}){
                box(u*x,1.78f,s*(z+.04f),1.14f,1.15f,.12f,trim);
                box(u*x,1.78f,s*(z+.12f),.90f,.92f,.06f,glass);
            }
        }
        box(x+.03f,1.25f,0,.15f,2.24f,1.22f,timber);
        box(x+.12f,1.19f,0,.05f,1.96f,.96f,oak);
        box(x+.16f,1.14f,.29f,.06f,.075f,.075f,trim);
        box(x+.42f,2.62f,0,1.02f,.14f,2.08f,roof);
        box(-x*.45f,top-.10f,-z*.44f,.74f,2.12f,.79f,stone);
        box(-x*.45f,top+.92f,-z*.44f,.90f,.20f,.93f,timber);
    }else if(o.kind==Prop::Fence){
        bool along=o.hx>o.hz;float span=2*std::max(o.hx,o.hz);int qty=int(std::ceil(span/2.6f));
        for(int i=0;i<=qty;++i){float t=span*(float(i)/qty-.5f);Vec3 p=WorldMap::ground(o.p+point(along?t:0,along?0:t));
            addBox(m,p+Vec3{0,.58f,0},{.24f,1.22f,.24f},oak);}
        for(float y:{.41f,.85f})box(0,y,0,along?span:.14f,.18f,along?.14f:span,trim*.80f);
    }else if(o.kind==Prop::Crate){
        float x=o.hx,z=o.hz;box(0,x,0,2*x,2*x,2*z,oak);
        for(float y:{.14f,2*x-.14f})box(0,y,0,2*x+.035f,.13f,2*z+.035f,timber);
    }else if(o.kind==Prop::Boulder){
        addEllipsoid(m,o.p+Vec3{0,.20f*o.scale,0},{o.hx,.55f*o.scale,o.hz},stone,8,4);
    }else if(o.kind==Prop::Sign){
        box(0,.80f,0,.19f,1.68f,.19f,timber);box(.19f,1.37f,0,1.20f,.29f,.14f,oak);
        box(-.17f,1.06f,0,.93f,.23f,.13f,trim);
    }else if(o.kind==Prop::Lamp){
        box(0,1.05f,0,.19f,2.14f,.19f,timber);box(0,2.23f,0,.40f,.41f,.40f,{.98f,.77f,.39f});
        box(0,2.49f,0,.51f,.10f,.51f,timber);
    }
}
}
