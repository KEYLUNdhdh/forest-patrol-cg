#include "buildings.hpp"
#include <algorithm>
namespace fl {
namespace {
void beam(Mesh& out,Vec3 a,Vec3 b,float width,float thickness,Color color){
    Vec3 d=b-a;Mesh bar;addBox(bar,{}, {width,length(d),thickness},color);
    const float yaw=std::atan2(d.x,d.z),tilt=std::atan2(std::hypot(d.x,d.z),d.y);
    appendMesh(out,bar,translation((a+b)*.5f)*rotationY(yaw)*rotationX(tilt));
}
}
void drawProp(Mesh& m,const Instance& o){
    auto box=[&](float x,float y,float z,float w,float h,float d,Color c){addBox(m,o.p+Vec3{x,y,z},{w,h,d},c);};
    auto litPane=[&](float x,float y,float z,float w,float h,float d,Color c){
        auto first=m.vertices.size();box(x,y,z,w,h,d,c);
        for(size_t i=first;i<m.vertices.size();++i)m.vertices[i].textured=-2.f;
    };
    const Color timber{.32f,.215f,.14f},oak{.55f,.369f,.205f},trim{.78f,.64f,.41f},
                stone{.47f,.48f,.43f},glass{.32f,.55f,.57f};
    if(o.kind==Prop::House||o.kind==Prop::Cabin){
        bool farm=o.kind==Prop::House;float x=o.hx,z=o.hz,h=farm?3.25f:2.65f;
        auto wall=farm?Color{.99f,.82f,.47f}:Color{.78f,.83f,.66f};
        box(0,.22f,0,2*x,.68f,2*z,stone);box(0,(h+.48f)/2,0,2*x,h-.48f,2*z,wall);
        for(float s:{-1.f,1.f})for(float t:{-1.f,1.f})box(s*(x-.09f),h*.52f,t*(z-.09f),.24f,h,.24f,timber);
        for(float y:{.52f,h-.12f})box(0,y,0,2*x+.12f,.16f,2*z+.12f,timber);
        float top=h+(farm?2.3f:1.75f);
        auto V=[&](float a,float b,float c){return o.p+Vec3{a,b,c};};
        Color roof=farm?Color{.78f,.265f,.145f}:Color{.20f,.39f,.54f};
        for(float s:{-1.f,1.f}){
            m.tri(V(-x,h,s*z),V(x,h,s*z),V(0,top,s*z),wall);
            // Stagger the slate/terracotta courses; each tile is a sloped
            // facet with a proud lower lip and a narrow shadow-coloured edge.
            const int rows=farm?7:5, cols=farm?11:8;
            const float eave=x+.52f,end=z+.55f,step=2*end/cols;
            for(int row=0;row<rows;++row){
                float u=float(row)/rows,v=float(row+1)/rows;
                for(int col=-1;col<cols;++col){
                    float left=std::max(-end,-end+(col+(row%2)*.5f)*step);
                    float right=std::min(end,-end+(col+1+(row%2)*.5f)*step);
                    if(right<=left)continue;
                    auto tile=[&](float t,float at,float lip){return V(s*t*eave,(top+.13f)*(1-t)+(h-.13f)*t+lip,at);};
                    Vec3 a=tile(u,left,.025f),b=tile(u,right,.025f),c=tile(v,right,.10f),d=tile(v,left,.10f);
                    float tone=.90f+.036f*((row*7+(col+2)*13+int(s+1))%7);
                    if(s>0)m.quad(a,b,c,d,roof*tone);else m.quad(d,c,b,a,roof*tone);
                    m.quad(d,c,tile(v,right,0),tile(v,left,0),roof*.59f);
                }
            }
            beam(m,V(-x,h,s*(z+.045f)),V(0,top,s*(z+.045f)),.16f,.20f,timber);
            beam(m,V(0,top,s*(z+.045f)),V(x,h,s*(z+.045f)),.16f,.20f,timber);
            for(float k:{-.5f,0.f,.5f})box(k*x,h+(top-h)*(1-std::abs(k))*.5f,s*(z+.04f),.17f,(top-h)*(1-std::abs(k)),.16f,timber);
            box(s*(x+.48f),h-.16f,0,.13f,.20f,2*z+1.1f,timber);
            for(float k:{-.53f,.50f}){
                box(s*(x+.03f),1.82f,k*z,.13f,1.3f,1.52f,trim);
                litPane(s*(x+.11f),1.83f,k*z,.06f,1.02f,1.22f,glass);
                box(s*(x+.15f),1.83f,k*z,.05f,1.02f,.09f,timber);
                box(s*(x+.15f),1.83f,k*z,.05f,.08f,1.22f,timber);
                Color shutters=farm?Color{.15f,.49f,.47f}:Color{.60f,.31f,.18f};
                for(float t:{-1.f,1.f})box(s*(x+.09f),1.81f,k*z+t*.91f,.11f,1.13f,.34f,shutters);
                box(s*(x+.18f),1.10f,k*z,.37f,.24f,1.56f,oak);
                for(int j=-2;j<=2;++j){
                    Vec3 p=V(s*(x+.22f),1.30f,k*z+j*.27f);
                    addEllipsoid(m,p,{.18f,.15f,.20f},{.25f,.53f,.20f},5,3);
                    addEllipsoid(m,p+Vec3{0,.11f,0},{.10f,.09f,.11f},j%2?Color{.96f,.27f,.30f}:Color{1,.77f,.26f},5,3);
                }
            }
            for(float u:{-.52f,.52f}){
                box(u*x,1.78f,s*(z+.04f),1.14f,1.15f,.12f,trim);
                litPane(u*x,1.78f,s*(z+.12f),.90f,.92f,.06f,glass);
            }
        }
        box(x+.03f,1.25f,0,.15f,2.24f,1.22f,timber);
        box(x+.12f,1.19f,0,.05f,1.96f,.96f,oak);
        box(x+.16f,1.14f,.29f,.06f,.075f,.075f,trim);
        box(x+.42f,2.62f,0,1.02f,.14f,2.08f,roof);
        box(-x*.45f,top-.10f,-z*.44f,.74f,2.12f,.79f,stone);
        box(-x*.45f,top+.92f,-z*.44f,.90f,.20f,.93f,timber);
        box(0,top+.17f,0,.30f,.20f,2*z+1.22f,roof*1.14f);
    }else if(o.kind==Prop::Cart){
        box(0,.61f,0,2.04f,.17f,1.18f,oak);
        for(float s:{-1.f,1.f}){
            box(0,.89f,s*.55f,2.04f,.37f,.10f,oak);
            box(s*.96f,.89f,0,.10f,.37f,1.06f,trim);
            box(1.18f,.54f,s*.36f,.80f,.11f,.10f,timber);
            auto w=[&](float a){return o.p+Vec3{-.25f+.46f*std::cos(a),.49f+.46f*std::sin(a),s*.73f};};
            for(int i=0;i<12;++i){
                beam(m,w(i*pi/6),w((i+1)*pi/6),.10f,.11f,timber);
                if(i%2==0)beam(m,o.p+Vec3{-.25f,.49f,s*.73f},w(i*pi/6),.048f,.055f,trim);
            }
        }
        for(int j=0;j<3;++j)for(int k=0;k<5;++k){
            Vec3 p=o.p+Vec3{-.70f+.34f*k,1.09f+(k%2)*.06f,-.34f+.32f*j};
            addEllipsoid(m,p,{.19f,.16f,.17f},k<3?Color{.84f,.21f,.12f}:Color{.91f,.63f,.19f},6,4);
        }
    }else if(o.kind==Prop::Hay){
        for(int i=-1;i<=1;++i){
            float w=i==0?.83f:1.f;
            box(i==0?0:i*o.hx*.49f,i==0?1.22f:.48f,0,o.hx*.95f*w,.88f*w,2*o.hz*w,{.93f,.68f,.22f});
            for(float z:{-.53f,.53f})box(i==0?0:i*o.hx*.49f,i==0?1.22f:.48f,z*o.hz*w,
                o.hx*.95f*w+.025f,.88f*w+.025f,.065f,{.53f,.37f,.13f});
        }
    }else if(o.kind==Prop::FallenLog){
        // Flat sawn end-grain, including two rings, is visible from the path.
        for(int i=0;i<10;++i){
            auto p=[&](float x,int j,float r){float a=2*pi*j/10;return o.p+Vec3{x,.39f+r*std::cos(a),r*std::sin(a)};};
            m.quad(p(-o.hx,i,.40f),p(-o.hx,i+1,.40f),p(o.hx,i+1,.36f),p(o.hx,i,.36f),i%3?oak:timber);
            for(float s:{-1.f,1.f}){
                float x=s*o.hx,rad=s<0?.40f:.36f;
                m.quad(p(x,i,rad),p(x,i+1,rad),p(x,i+1,rad*.75f),p(x,i,rad*.75f),trim);
                m.quad(p(x,i,rad*.75f),p(x,i+1,rad*.75f),p(x,i+1,rad*.62f),p(x,i,rad*.62f),oak);
                m.tri(p(x,i,0),p(x,i,rad*.62f),p(x,i+1,rad*.62f),trim);
            }
        }
        beam(m,o.p+Vec3{-.3f,.51f,0},o.p+Vec3{-.70f,1.04f,.13f},.18f,.17f,timber);
        for(int j=0;j<8;++j){
            Vec3 p=WorldMap::ground(o.p+point(-1.7f+.44f*j,.69f+.25f*std::cos(j*1.9f)));
            float h=.19f+.03f*(j%3);
            addBox(m,p+Vec3{0,h*.5f,0},{.061f,h,.059f},trim);
            addEllipsoid(m,p+Vec3{0,h,0},{h*.64f,h*.36f,h*.64f},{.83f,.30f,.14f},7,3);
        }
    }else if(o.kind==Prop::Fence){
        bool along=o.hx>o.hz;float span=2*std::max(o.hx,o.hz);int qty=int(std::ceil(span/2.6f));
        for(int i=0;i<=qty;++i){float t=span*(float(i)/qty-.5f);Vec3 p=WorldMap::ground(o.p+point(along?t:0,along?0:t));
            addBox(m,p+Vec3{0,.58f,0},{.24f,1.22f,.24f},oak);}
        for(float y:{.41f,.85f})box(0,y,0,along?span:.14f,.18f,along?.14f:span,trim*.80f);
    }else if(o.kind==Prop::Crate){
        float x=o.hx,z=o.hz;box(0,x,0,2*x,2*x,2*z,oak);
        for(float y:{.14f,2*x-.14f})box(0,y,0,2*x+.035f,.13f,2*z+.035f,timber);
    }else if(o.kind==Prop::Boulder){
        addEllipsoid(m,o.p+Vec3{0,.20f*o.scale,0},{o.hx,.55f*o.scale,o.hz},stone*(.88f+.085f*(o.id%4)),7,4);
        if(o.id%3!=0)addEllipsoid(m,o.p+Vec3{.08f*o.hx,.61f*o.scale,0},
            {.63f*o.hx,.12f*o.scale,.62f*o.hz},{.40f,.52f,.28f},6,3);
    }else if(o.kind==Prop::Sign){
        box(0,.80f,0,.19f,1.68f,.19f,timber);box(.19f,1.37f,0,1.20f,.29f,.14f,oak);
        box(-.17f,1.06f,0,.93f,.23f,.13f,trim);
    }else if(o.kind==Prop::Lamp){
        box(0,1.05f,0,.19f,2.14f,.19f,timber);litPane(0,2.23f,0,.40f,.41f,.40f,{.98f,.77f,.39f});
        box(0,2.49f,0,.51f,.10f,.51f,timber);
    }
}
}
