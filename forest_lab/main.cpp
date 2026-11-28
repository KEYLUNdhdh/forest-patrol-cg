#ifdef _WIN32
#include <windows.h>
#include <fcntl.h>
#include <io.h>
#endif
#include "forest.hpp"
#include "motion.hpp"
#include "lens_controls.hpp"
#include "render.hpp"
#include "robot.hpp"
#include "prediction_line.hpp"
#include "tree_fade.hpp"
#include "daylight.hpp"
#include "demo_guide.hpp"
#include <GLFW/glfw3.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <optional>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using namespace fl;
namespace fs=std::filesystem;

constexpr const wchar_t* viewNames[]={L"人物越肩 · 追踪兔子",L"正交正视图",L"正交侧视图",L"正交顶视图",L"自由相机",L"机器人偏肩镜头",L"上帝视角"};

struct Options {
    int width=1200,height=750,depth=3;
    float seconds=0, arm=0;
    CharacterModel model=CharacterModel::Block;
    bool path=false,menu=false,hud=true,light=true,texture=true,showcase=false,showcaseLong=false;
    Mode mode=Mode::Patrol;
    View view=View::Rabbit;
    std::optional<float> orbitDegrees;
    std::optional<std::array<Vec3,2>> freePose;
    bool nav=false,patrolRoute=false;
    bool demoGuide=false;
    int demoStep=0;
    unsigned rabbitSeed=2026;
    bool rabbitSeedExplicit=false;
    bool opaqueReference=false;
    bool night=false,twilight=false,farmRun=false,stats=false,benchmark=false;
    bool showcaseAudit=false;
    std::optional<float> showcaseAt;
    fs::path capture,asset;
};
void help() {
    std::cout<<"Forest Lab - interactive computer graphics experiment\n"
             <<"Usage: forest_lab [--capture frame.ppm] [--size WIDTHxHEIGHT]\n"
             <<"  --view rabbit|front|side|top|free|follow|overview  --mode manual|patrol|chase\n"
             <<"  --time day|night|dusk  (dusk starts the same live day-to-night transition)\n"
             <<"  --seconds N  --depth 1..4  --obj  --path (rabbit history + forecast)  --patrol-route  --menu  --arm\n"
             <<"  --no-hud  --no-light  --no-texture  --asset MODEL.obj\n"
             <<"  --model block|obj|batman  (O cycles available models; --obj / --batman are aliases)\n"
             <<"  --orbit-deg N       initial right-drag bearing for scene or follow\n"
             <<"  --opaque-reference  capture the same frame without fading (requires --capture)\n"
             <<"  --benchmark         time 180 real OpenGL frames after --seconds of simulation\n"
             <<"  --stats             log movement, navigation and average frame time\n"
             <<"  --nav               show the live chase route and last planning decision [V]\n"
             <<"  --demo-guide        show the REPORT.md presentation hints [F1]\n"
             <<"  --demo-step 1..10   open a presentation step (F2/F3: previous/next)\n"
             <<"  --rabbit-seed N     choose the rabbit behaviour seed (omit for a fresh random run)\n"
             <<"  --free-pose X Y Z TX TY TZ   free camera position and look target\n"
             <<"  --farm-run          replay the farmhouse gate pursuit\n"
             <<"  --showcase          27 seconds of 24 fps PPM frames on stdout\n"
             <<"  --showcase-long     5 minutes of 30 fps PPM frames on stdout\n";
    std::cout<<"  --showcase-audit    rehearse the 5-minute storyboard and verify its events\n"
             <<"  --showcase-at N     capture storyboard time N (requires --capture, 0 <= N < 300)\n";
}
Options args(int argc,char** argv) {
    Options o;
    const auto argFloat=[](const std::string& s){
        std::size_t pos=0; const float v=std::stof(s,&pos);
        if(pos!=s.size()||!std::isfinite(v)) throw std::runtime_error("Invalid number: "+s);
        return v;
    };
    const auto argInt=[](const std::string& s){
        std::size_t pos=0; const int v=std::stoi(s,&pos);
        if(pos!=s.size()) throw std::runtime_error("Invalid integer: "+s);
        return v;
    };
    for(int i=1;i<argc;++i) {
        const std::string key=argv[i];
        const auto take=[&]() -> std::string {if(++i>=argc)throw std::runtime_error("Missing value for "+key);return argv[i];};
        if(key=="--capture") o.capture=fs::path(take());
        else if(key=="--asset") o.asset=fs::path(take());
        else if(key=="--seconds") o.seconds=argFloat(take());
        else if(key=="--nav")o.nav=true;
        else if(key=="--demo-guide")o.demoGuide=true;
        else if(key=="--demo-step"){
            const int step=argInt(take());
            if(step<1||step>static_cast<int>(demoSteps.size()))throw std::runtime_error("Demo step must be 1..10.");
            o.demoStep=step-1;o.demoGuide=true;
        }
        else if(key=="--rabbit-seed"){int n=argInt(take());if(n<0)throw std::runtime_error("Expected a nonnegative seed");o.rabbitSeed=static_cast<unsigned>(n);o.rabbitSeedExplicit=true;}
        else if(key=="--free-pose"){
            std::array<Vec3,2> pose;for(auto& p:pose)p={argFloat(take()),argFloat(take()),argFloat(take())};
            if(length(pose[1]-pose[0])<.01f)throw std::runtime_error("Free camera needs a distinct target");
            o.freePose=pose;o.view=View::Free;
        }
        else if(key=="--orbit-deg") o.orbitDegrees=argFloat(take());
        else if(key=="--opaque-reference") o.opaqueReference=true;
        else if(key=="--depth") o.depth=argInt(take());
        else if(key=="--time"){
            const auto s=take();o.night=s=="night";o.twilight=s=="dusk";
            if(!o.night&&!o.twilight&&s!="day")throw std::runtime_error("Unknown time: "+s);
        }
        else if(key=="--size") {
            auto s=take();auto p=s.find('x');if(p==std::string::npos) throw std::runtime_error("Expected WIDTHxHEIGHT");
            o.width=argInt(s.substr(0,p));o.height=argInt(s.substr(p+1));
        } else if(key=="--view") {
            auto s=take();if(s=="scene")s="rabbit"; // older capture scripts
            const std::vector<std::string> names={"rabbit","front","side","top","free","follow","overview"};
            auto p=std::find(names.begin(),names.end(),s);
            if(p==names.end()) throw std::runtime_error("Unknown view: "+s);
            o.view=static_cast<View>(p-names.begin());
        } else if(key=="--mode") {
            const auto s=take();
            if(s=="manual")o.mode=Mode::Manual;else if(s=="patrol")o.mode=Mode::Patrol;
            else if(s=="chase")o.mode=Mode::Chase;else throw std::runtime_error("Unknown mode: "+s);
        } else if(key=="--obj")o.model=CharacterModel::Obj;
        else if(key=="--batman")o.model=CharacterModel::Batman;
        else if(key=="--model") {
            const auto name=take();
            if(name=="block")o.model=CharacterModel::Block;
            else if(name=="obj")o.model=CharacterModel::Obj;
            else if(name=="batman")o.model=CharacterModel::Batman;
            else throw std::runtime_error("Unknown model: "+name+" (expected block, obj or batman)");
        }
        else if(key=="--path")o.path=true;
        else if(key=="--patrol-route")o.patrolRoute=true;
        else if(key=="--menu")o.menu=true;
        else if(key=="--benchmark")o.benchmark=true;
        else if(key=="--stats")o.stats=true;
        else if(key=="--farm-run")o.farmRun=true;
        else if(key=="--showcase")o.showcase=true;
        else if(key=="--showcase-long")o.showcaseLong=true;
        else if(key=="--showcase-audit")o.showcaseAudit=true;
        else if(key=="--showcase-at")o.showcaseAt=argFloat(take());
        else if(key=="--arm")o.arm=0.95f;
        else if(key=="--no-hud")o.hud=false;
        else if(key=="--no-light")o.light=false;
        else if(key=="--no-texture")o.texture=false;
        else throw std::runtime_error("Unknown option: "+key);
    }
    if(o.width<320||o.height<240||o.width>3600||o.height>2200||o.depth<1||o.depth>4||o.seconds<0||o.seconds>180) {
        throw std::runtime_error("Size must be 320x240..3600x2200, depth 1..4, and seconds 0..180.");
    }
    if(o.benchmark&&(o.showcase||o.showcaseLong||!o.capture.empty()))throw std::runtime_error("Benchmark cannot be combined with capture or showcase.");
    if((o.showcase||o.showcaseLong)&&!o.capture.empty())throw std::runtime_error("Choose either --showcase or --capture.");
    if(o.opaqueReference&&o.capture.empty())throw std::runtime_error("--opaque-reference requires --capture.");
    if(o.showcaseAt&&(o.capture.empty()||*o.showcaseAt<0||*o.showcaseAt>=300||o.seconds!=0))
        throw std::runtime_error("--showcase-at requires --capture, time 0..<300, and no --seconds.");
    if(o.showcaseAudit&&(o.showcase||o.showcaseLong||o.benchmark||!o.capture.empty()))
        throw std::runtime_error("--showcase-audit cannot be combined with recording, capture or benchmark.");
    if((o.showcaseLong||o.showcaseAudit||o.showcaseAt)&&!o.rabbitSeedExplicit){o.rabbitSeed=2026;o.rabbitSeedExplicit=true;}
    if(!o.rabbitSeedExplicit){
        std::random_device rd;
        const auto now=static_cast<unsigned long long>(std::chrono::high_resolution_clock::now().time_since_epoch().count());
        o.rabbitSeed=rd()^static_cast<unsigned>(now)^static_cast<unsigned>(now>>32);
    }
    return o;
}
fs::path exeDir(const char* argv0) {
#ifdef _WIN32
    wchar_t path[32768];
    auto n=GetModuleFileNameW(nullptr,path,static_cast<DWORD>(sizeof(path)/sizeof(*path)));
    if(n && n<sizeof(path)/sizeof(*path)) return fs::path(std::wstring(path,n)).parent_path();
#endif
    return fs::absolute(fs::path(argv0)).parent_path();
}
struct Glfw {
    Glfw() {
        glfwSetErrorCallback([](int code,const char* msg){std::cerr<<"GLFW "<<code<<": "<<msg<<'\n';});
        if(!glfwInit()) throw std::runtime_error("Could not initialize GLFW.");
    }
    ~Glfw(){glfwTerminate();}
};
struct Window {
    GLFWwindow* handle=nullptr;
    explicit Window(const Options& o) {
        glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR,3);
        glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR,3);
        glfwWindowHint(GLFW_OPENGL_PROFILE,GLFW_OPENGL_CORE_PROFILE);
        glfwWindowHint(GLFW_SAMPLES,4);
        glfwWindowHint(GLFW_STENCIL_BITS,8);
        const bool interactive=o.capture.empty()&&!o.showcase&&!o.showcaseLong&&!o.showcaseAudit&&!o.benchmark;
        glfwWindowHint(GLFW_VISIBLE,interactive?GLFW_TRUE:GLFW_FALSE);
        handle=glfwCreateWindow(o.width,o.height,u8"森林巡检 · 计算机图形学实验",nullptr,nullptr);
        if(!handle) throw std::runtime_error("Could not create an OpenGL 3.3 Core window.");
        glfwMakeContextCurrent(handle);
        if(!gladLoadGL((GLADloadfunc)glfwGetProcAddress)){glfwDestroyWindow(handle);throw std::runtime_error("GLAD initialization failed.");}
        GLint stencilBits=0;
        glGetFramebufferAttachmentParameteriv(GL_DRAW_FRAMEBUFFER,GL_STENCIL,GL_FRAMEBUFFER_ATTACHMENT_STENCIL_SIZE,&stencilBits);
        if(stencilBits<8){glfwDestroyWindow(handle);throw std::runtime_error("Tree fading requires an 8-bit stencil buffer.");}
        glfwSetWindowSizeLimits(handle,320,240,GLFW_DONT_CARE,GLFW_DONT_CARE);
        glfwSwapInterval(interactive?1:0);
    }
    ~Window(){glfwDestroyWindow(handle);}
};

class App {
    GLFWwindow* w_;
    Renderer renderer_;
    WorldMap world_;
    CollisionWorld solids_{world_};
    Motion motion_{world_,solids_};
    Chunks chunks_;
    std::array<Buffer,64> chunkBuffers_;
    std::array<TreeFade,64> fades_;
    std::array<bool,64> activeFade_{};
    Buffer horizon_,fringe_,sky_,actors_,shadow_,route_,rabbitTrack_,rabbitTip_,guides_,points_,hud_;
    std::uint64_t trailRevision_=0;
    bool guidesVisible_=false;
    bool navVisible_=false,patrolRouteVisible_=false;
    RabbitForecast forecast_;
    Buffer predictionLine_;
    Buffer navPath_;
    static constexpr Color navInk{1.f,.84f,.13f};
    static constexpr Color patrolInk{.13f,.94f,.93f},rabbitInk{.87f,.23f,.55f},predictionInk{.96f,.47f,.70f};
    Robot robot_,batman_;
    Mesh actorMesh_;
    LensControls lens_;
    Daylight daylight_;
    int depth_;
    CharacterModel model_;
    bool path_,menu_,hudVisible_,light_,texture_,paused_=false,objLoaded_=false,batmanLoaded_=false;
    bool demoVisible_=false,recordingLayout_=false;
    int demoStep_=0;
    int showcaseWidth_=0,showcaseHeight_=0;
    bool showcaseFarmCaught_=false,showcaseFreeCaught_=false,showcaseFarmGate_=false;
    bool dragging_=false;
    double mouseX_=0,mouseY_=0;
    Composition composition_;

    int heldMoveKeys_=0;
    Vec3 moveForward_{};

    float actorScale_=1,turn_=0,arm_=0;
    Vec3 freePos_={-3.5f,3.1f,-10.0f};
    float freeYaw_=-0.58f,freePitch_=-0.19f;
    std::wstring assetNotice_;

    struct Camera {Vec3 eye,look,up;bool ortho;float extent;};
    struct Button {const wchar_t* label; int action; bool active=false;};
    enum {Menu=1000, Manual, Patrol, Chase, Skin, Wave, Path, DepthDown, DepthUp,
          Light, Texture, Pause, Reset, Quit, RabbitView, Front, Side, Top, Free, Follow, Overview, TimeSwitch, FarmRun,
          Guides, Nav, PatrolRoute, RobotSpeedRow, RabbitSpeedRow, RobotSlower, RobotFaster, RabbitSlower, RabbitFaster};
    enum {DemoHints=1100,DemoPrevious,DemoNext};
    static constexpr float demoWidth=330,demoHeight=470,demoTop=146,demoListTop=48,demoRowHeight=20;
    static Vec3 yawDir(float angle){return {std::sin(angle),0,std::cos(angle)};}
    bool mapOverlay()const{return path_||patrolRouteVisible_||guidesVisible_||navVisible_;}
    bool inspection() const {return lens_.view==View::Front||lens_.view==View::Side||(lens_.view==View::Top&&!mapOverlay());}
    bool dynamicLens()const{return lens_.dynamic();}
    CameraSubjects subjects()const{
        return {motion_.robot.position,motion_.rabbit.feet(),motion_.robot.yaw+turn_,actorScale_,motion_.rabbit.yaw,motion_.rabbit.hop};
    }
    Camera camera()const {
        const auto& a=motion_.robot;
        const Vec3 p=a.position+Vec3{0,0.88f*actorScale_,0};
        const float yaw=a.yaw+turn_;
        const Vec3 forward=yawDir(yaw),right=yawDir(yaw+pi/2);
        if(lens_.view==View::Overview){
            const Vec3 center{0,1.0f,0};
            Vec3 back=yawDir(lens_.overviewYaw)*std::cos(lens_.overviewPitch)+Vec3{0,std::sin(lens_.overviewPitch),0};
            return {center+back*155.f,center,{0,1,0},true,lens_.overviewSpan};
        }
        if(lens_.view==View::Front)return {p+7*forward,p,{0,1,0},true,1.62f*actorScale_};
        if(lens_.view==View::Side)return {p+7*right,p,{0,1,0},true,1.62f*actorScale_};
        if(lens_.view==View::Top) {
            if(mapOverlay())return {{0,100,0},{0,0,0},{0,0,-1},true,67.f};
            return {p+Vec3{0,10,0},p,forward,true,2.05f*actorScale_};
        }
        if(lens_.view==View::Free) {
            auto dir=yawDir(freeYaw_)*std::cos(freePitch_)+Vec3{0,std::sin(freePitch_),0};
            return {freePos_,freePos_+dir,{0,1,0},false,0};
        }
        const auto& frame=composition_.frame();
        return {frame.eye,frame.look,{0,1,0},false,0};
    }
    void frameActors(float dt) {
        if(!dynamicLens())return;
        int w,h;glfwGetFramebufferSize(w_,&w,&h);
        if(w>0&&h>0)composition_.update(subjects(),lens_.input(),
                                        float(w)/h,dt);
    }
    void rebuildForest() {
        std::vector<TreeFade::State> old(world_.instances.size());
        for(size_t i=0;i<chunks_.size();++i)
            for(size_t j=0;j<chunks_[i].trees.size();++j)old[chunks_[i].trees[j].id]=fades_[i].states[j];
        chunks_=buildCountryside(world_,depth_);
        for(size_t i=0;i<chunks_.size();++i){
            chunkBuffers_[i].upload(chunks_[i].mesh,GL_STATIC_DRAW);
            fades_[i].reset(chunks_[i].trees.size());activeFade_[i]=false;
            for(size_t j=0;j<chunks_[i].trees.size();++j){
                auto state=old[chunks_[i].trees[j].id];fades_[i].states[j]=state;
                activeFade_[i]|=state.opacity<1.f;
            }
        }
        renderer_.setGroundShade(bakeGround(world_,chunks_));
    }
    static void ribbon(Mesh& mesh,Vec3 a,Vec3 b,float width,float lift,Color color){
        Vec3 delta=xz(b-a);float dist=length(delta);
        if(dist<.0001f)return;
        Vec3 side=point(-delta.z,delta.x)*(width/dist);
        a.y+=lift;b.y+=lift;
        mesh.quad(a+side,b+side,b-side,a-side,color);
    }
    void drawPaths(){
        const auto& trail=motion_.rabbitTrail();
        const auto& samples=trail.points();
        if(trailRevision_!=trail.revision()){
            Mesh mesh;
            for(size_t i=1;i<samples.size();++i)
                ribbon(mesh,samples[i-1],samples[i],.095f,.105f,rabbitInk);
            rabbitTrack_.upload(mesh,GL_DYNAMIC_DRAW);
            trailRevision_=trail.revision();
        }
        renderer_.draw(rabbitTrack_,1);
        Mesh marker;
        addEllipsoid(marker,motion_.rabbit.position+Vec3{0,.14f,0},{.25f,.12f,.25f},rabbitInk,10,3);
        rabbitTip_.upload(marker,GL_STREAM_DRAW);renderer_.draw(rabbitTip_,1);
        // Join the most recent stored sample to the rabbit's actual feet.
        Mesh tip;ribbon(tip,samples.back(),motion_.rabbit.position,.17f,.105f,rabbitInk);
        if(!tip.vertices.empty()){rabbitTip_.upload(tip,GL_STREAM_DRAW);renderer_.draw(rabbitTip_,1);}
        const int first=forecast_.update(motion_);
        const auto& samplesAhead=forecast_.saved().points;
        const auto dashes=predictionLine(motion_.rabbit.position,samplesAhead.data()+first+1,
                                         RabbitPrediction::horizon,predictionInk);
        if(!dashes.vertices.empty()){predictionLine_.upload(dashes,GL_STREAM_DRAW);renderer_.draw(predictionLine_,1);}
    }
    void drawNavigation(){
        const auto& f=motion_.follower;
        if(motion_.mode!=Mode::Chase||motion_.chaseState==ChaseState::Caught||!f.initialized)return;
        Mesh line;Vec3 from=motion_.robot.position;
        for(size_t i=f.next;i<f.route.points.size();++i){
            Vec3 to=WorldMap::ground(f.route.points[i]);
            int steps=std::max(1,int(std::ceil(gap(from,to)/.50f)));
            Vec3 prev=from;
            for(int j=1;j<=steps;++j){
                auto p=WorldMap::ground(from+(to-from)*(float(j)/steps));
                ribbon(line,prev,p,.14f,.19f,navInk);prev=p;
            }
            addEllipsoid(line,to+Vec3{0,.23f,0},{.34f,.13f,.34f},navInk,8,3);from=to;
        }
        if(!line.vertices.empty()){navPath_.upload(line,GL_STREAM_DRAW);renderer_.draw(navPath_,1);}
    }
    void buildOverlay() {
        Mesh route,lines,points;
        std::vector<bool> drawn(world_.roads.edges.size());
        for(auto leg:PatrolController::trip){
            if(drawn[leg.edge])continue; // out-and-back legs share one line
            drawn[leg.edge]=true;
            const auto& edge=world_.roads.edges[leg.edge];
            for(float s=0;s<edge.length();s+=1.6f){
                float end=std::min(s+1.14f,edge.length());
                for(float t=s;t<end;t+=.32f)
                    ribbon(route,WorldMap::ground(edge.at(t)),WorldMap::ground(edge.at(std::min(t+.32f,end))),.21f,.058f,patrolInk);
            }
        }
        for(const auto& edge:world_.roads.edges){
        const auto& controls=edge.controls;
        for(std::size_t k=0;k+3<controls.size();k+=4) {
            for(std::size_t i=k;i<k+4;++i) {
                Vec3 p=WorldMap::ground(controls[i])+Vec3{0,.10f,0};
                const bool endpoint=i==k||i==k+3;
                const float sz=endpoint?.16f:.12f;
                addBox(points,p,{sz,.15f,sz},endpoint?Color{.92f,.98f,.83f}:Color{1,.66f,.26f});
                if(i<k+3){
                    lines.vertices.push_back({p,{},Color{.92f,.65f,.30f}});
                    lines.vertices.push_back({WorldMap::ground(controls[i+1])+Vec3{0,.10f,0},{},Color{.92f,.65f,.30f}});
                }
            }
        }
        }
        route_.upload(route,GL_STATIC_DRAW);guides_.upload(lines,GL_STATIC_DRAW);points_.upload(points,GL_STATIC_DRAW);
    }
    std::vector<Button> buttons() const {
        return {{L"手动控制",Manual,motion_.mode==Mode::Manual},{L"自动巡逻",Patrol,motion_.mode==Mode::Patrol},
                {L"追赶兔子",Chase,motion_.mode==Mode::Chase},{L"机器人速度",RobotSpeedRow},{L"兔子速度",RabbitSpeedRow},
                {L"兔子足迹与预测  [B]",Path,path_},{L"机器人巡逻路线  [Y]",PatrolRoute,patrolRouteVisible_},
                {L"追赶导航  [V]",Nav,navVisible_},{L"贝塞尔控制多边形  [G]",Guides,guidesVisible_},
                {L"切换角色模型  [O]",Skin,model_!=CharacterModel::Block},{L"抬起右臂",Wave,arm_!=0},
                {L"人物越肩追兔  [1]",RabbitView,lens_.view==View::Rabbit},{L"正视 / 侧视 / 顶视",Front,lens_.view>=View::Front&&lens_.view<=View::Top},
                {L"自由相机",Free,lens_.view==View::Free},{L"偏肩跟随镜头  [6]",Follow,lens_.view==View::Follow},
                {L"上帝视角  [7]",Overview,lens_.view==View::Overview},
                {daylight_.nightTarget()?L"切换到白天  [N]":L"切换到夜间  [N]",TimeSwitch},
                {L"减少植物分枝",DepthDown},{L"增加植物分枝",DepthUp},{L"光照",Light,light_},{L"地面纹理",Texture,texture_},
                {paused_?L"继续":L"暂停",Pause,paused_},{L"复位场景",Reset},{L"农舍追赶演示",FarmRun},{L"退出",Quit}};
    }
    void action(int cmd) {
        switch(cmd){
        case Menu: menu_=!menu_;break;
        case DemoHints:demoVisible_=!hudVisible_||!demoVisible_;hudVisible_=true;break;
        case DemoPrevious:case DemoNext:
            demoVisible_=hudVisible_=true;
            demoStep_=std::clamp(demoStep_+(cmd==DemoPrevious?-1:1),0,static_cast<int>(demoSteps.size())-1);break;
        case Manual:motion_.setMode(Mode::Manual);break;
        case Patrol:turn_=0;motion_.setMode(Mode::Patrol);paused_=false;break;
        case Chase:turn_=0;motion_.setMode(Mode::Chase);paused_=false;break;
        case Skin:model_=nextModel(model_,objLoaded_,batmanLoaded_);break;
        case Wave:arm_=arm_==0?.95f:0;break;
        case Path:path_=!path_;forecast_.invalidate();break;
        case PatrolRoute:patrolRouteVisible_=!patrolRouteVisible_;break;
        case Guides:guidesVisible_=!guidesVisible_;break;
        case Nav:navVisible_=!navVisible_;break;
        case RobotSlower:case RobotFaster:motion_.adjustSpeed(Mover::Robot,cmd==RobotSlower?-1:1);break;
        case RabbitSlower:case RabbitFaster:motion_.adjustSpeed(Mover::Rabbit,cmd==RabbitSlower?-1:1);break;
        case DepthDown:if(depth_>1){--depth_;rebuildForest();}break;
        case DepthUp:if(depth_<4){++depth_;rebuildForest();}break;
        case Light:light_=!light_;break;case Texture:texture_=!texture_;break;
        case Pause:paused_=!paused_;break;
        case Quit:glfwSetWindowShouldClose(w_,GLFW_TRUE);break;
        case FarmRun:
        case Reset:
            if(cmd==FarmRun)navVisible_=true;
            motion_.reset(cmd==FarmRun);motion_.setMode(Mode::Patrol);
            lens_=LensControls(View::Rabbit);actorScale_=1;turn_=arm_=0;paused_=false;
            heldMoveKeys_=0;composition_.reset();frameActors(0);break;
        case Overview:lens_.select(View::Overview);heldMoveKeys_=0;break;
        case TimeSwitch:daylight_.toggle();break;
        case RabbitView:
            if(lens_.view!=View::Rabbit&&lens_.view!=View::Follow)composition_.reset();
            heldMoveKeys_=0;lens_.select(View::Rabbit);frameActors(0);break;
        case Front:
            lens_.view=lens_.view==View::Front?View::Side:lens_.view==View::Side?View::Top:View::Front;break;
        case Side:lens_.view=View::Side;break;
        case Top:lens_.view=View::Top;break;
        case Follow:
            if(lens_.view!=View::Rabbit&&lens_.view!=View::Follow)composition_.reset();
            heldMoveKeys_=0;lens_.select(View::Follow);frameActors(0);break;
        case Free:{
            if(lens_.view!=View::Free) {
                auto c=camera();auto f=normalize(c.look-c.eye);freePos_=c.eye;
                freeYaw_=std::atan2(f.x,f.z);freePitch_=std::clamp(std::asin(f.y),-1.44f,1.44f);
            }lens_.view=View::Free;break;
        }
        }
    }
    static void blob(Mesh& m,Vec3 p,float rx,float rz,float opacity) {
        const Vec3 c=WorldMap::ground(p)+Vec3{0,.027f,0};
        const auto ring=[&](float a){return WorldMap::ground(c+point(rx*std::cos(a),rz*std::sin(a)))+Vec3{0,.027f,0};};
        for(int i=0;i<22;++i) {
            const Vec3 n={0,1,0},col={.045f,.071f,.042f};
            m.vertices.push_back({c,n,col,0,0,opacity});
            m.vertices.push_back({ring(2*pi*i/22),n,col});
            m.vertices.push_back({ring(2*pi*(i+1)/22),n,col});
        }
    }
    float uiScale(int w,int h) const {return std::clamp(std::min(h/750.f,w/710.f),.30f,1.50f);}
    std::wstring rateLabel(Mover who)const{return std::to_wstring(int(motion_.speedFactor(who)*100))+L"%";}
    float menuX(int w,float scale)const{return w-208*scale;}
    void drawDemoGuide(Mesh& m,float s) {
        const float x=14*s,y=demoTop*s;
        const Color paper{.87f,.94f,.86f},sub{.59f,.72f,.66f},green{.54f,.93f,.77f},bg{.063f,.116f,.103f},line{.16f,.26f,.22f};
        panel(m,x,y,demoWidth*s,demoHeight*s,bg);
        panel(m,x,y,3*s,demoHeight*s,green);
        renderer_.label(m,x+12*s,y+9*s,16*s,paper,L"演示提示  ·  3–5 分钟");
        renderer_.label(m,x+12*s,y+30*s,11*s,sub,L"按 REPORT.md 第 11 节排列 · 点击选择步骤");
        for(int i=0;i<static_cast<int>(demoSteps.size());++i){
            const float row=y+(demoListTop+i*demoRowHeight)*s;
            const bool current=i==demoStep_;
            if(current)panel(m,x+10*s,row,(demoWidth-20)*s,(demoRowHeight-2)*s,line);
            renderer_.label(m,x+16*s,row+s,13*s,current?green:sub,(i<9?L"0":L"")+std::to_wstring(i+1));
            renderer_.label(m,x+47*s,row+s,14*s,current?green:paper,demoSteps[i].title);
            if(current)renderer_.label(m,x+278*s,row+2*s,11*s,green,L"当前");
        }
        const auto& step=demoSteps[demoStep_];
        panel(m,x+12*s,y+252*s,(demoWidth-24)*s,s,line);
        renderer_.label(m,x+12*s,y+263*s,16*s,paper,step.title);
        renderer_.label(m,x+208*s,y+267*s,11*s,sub,step.section);
        renderer_.label(m,x+12*s,y+289*s,11*s,green,L"操作按键");
        for(int i=0;i<3;++i)renderer_.label(m,x+12*s,y+(306+18*i)*s,13*s,paper,step.controls[i]);
        renderer_.label(m,x+12*s,y+365*s,11*s,green,L"讲解重点");
        for(int i=0;i<2;++i)renderer_.label(m,x+12*s,y+(382+18*i)*s,13*s,paper,step.talking[i]);
        renderer_.label(m,x+12*s,y+424*s,11*s,{1,.75f,.43f},step.reminder);
        panel(m,x+12*s,y+446*s,94*s,24*s,line);
        panel(m,x+114*s,y+446*s,94*s,24*s,line);
        panel(m,x+216*s,y+446*s,102*s,24*s,line);
        renderer_.label(m,x+19*s,y+450*s,12*s,demoStep_?paper:sub,L"上一步 [F2]");
        renderer_.label(m,x+121*s,y+450*s,12*s,demoStep_+1<static_cast<int>(demoSteps.size())?paper:sub,L"下一步 [F3]");
        renderer_.label(m,x+230*s,y+450*s,12*s,paper,L"收起 [F1]");
    }
    void drawHud(int w,int h,const Mat4& sceneVP) {
        Mesh m;
        const float s=uiScale(w,h),pad=14*s;
        const float bottom=h-(recordingLayout_?h*.12f:0.f);
        const Color paper={.87f,.94f,.86f},sub={.59f,.72f,.66f},green={.54f,.93f,.77f},bg={.063f,.116f,.103f},line={.16f,.26f,.22f};
        if(lens_.view==View::Overview){
            auto screen=[&](Vec3 p){auto q=transformPoint(sceneVP,WorldMap::ground(p)+Vec3{0,.4f,0});
                return point((q.x+1)*w*.5f,(1-q.y)*h*.5f);};
            for(Place id:{Place::Farm,Place::Cabin,Place::Meadow,Place::West}){
                const auto& node=world_.roads.node(id);auto p=screen(node.p);
                float tx=p.x+5*s,ty=p.z-14*s;
                float boxW=(std::wstring_view(node.name).size()*12+10)*s;
                if(tx<0||tx+boxW>w||ty<40*s||ty>h-45*s||(ty<pad+95*s&&tx<pad+260*s))continue;
                panel(m,tx,ty,boxW,19*s,bg);renderer_.label(m,tx+4*s,ty+2*s,12*s,paper,node.name);
            }
            auto pin=[&](Vec3 p,Color col){p=screen(p);panel(m,p.x-4*s,p.z-4*s,8*s,8*s,bg);
                panel(m,p.x-2.5f*s,p.z-2.5f*s,5*s,5*s,col);};
            pin(motion_.robot.position,{1,.60f,.16f});pin(motion_.rabbit.position,{1,.94f,.80f});
        }
        panel(m,pad,pad,260*s,113*s,bg);
        panel(m,pad,pad,3*s,113*s,green);
        const auto timeLabel=daylight_.nightTarget()?(daylight_.blend()<.99f?L"入夜中":L"夜间"):
                                                   (daylight_.blend()>.01f?L"天亮中":L"白天");
        renderer_.label(m,pad+15*s,pad+9*s,12.f*s,green,std::wstring(L"计算机图形学实验  /  ")+timeLabel);
        renderer_.label(m,pad+15*s,pad+22*s,24.f*s,paper,L"乡野森林巡检");
        const auto state=std::wstring(motion_.mode==Mode::Chase?L"追赶 / ":
             motion_.mode==Mode::Patrol?L"巡逻 / ":L"手动 / ")+
             (model_==CharacterModel::Batman?L"蝙蝠侠":model_==CharacterModel::Obj?L"OBJ 机器人":L"方块机器人");
        renderer_.label(m,pad+15*s,pad+52*s,14.f*s,sub,state);
        const wchar_t* status=viewNames[static_cast<int>(lens_.view)];
        if(paused_)status=L"已暂停";
        else if(motion_.mode==Mode::Chase) {
            if(std::string_view(motion_.status())=="CHASE: RABBIT SCATTER") status=L"兔子正在逃跑";
            else if(motion_.chaseState==ChaseState::Caught)status=L"已追上兔子";
            else if(motion_.chaseState==ChaseState::Pursuing)status=L"正在追赶";
            else status=L"等待可通行路线";
        }
        else if(motion_.mode==Mode::Patrol&&motion_.patrol.visits)status=world_.roads.node(motion_.patrol.lastPlace).name;
        else if(motion_.mode==Mode::Manual){
            for(auto& n:world_.roads.nodes)if(gap(n.p,motion_.robot.position)<2.4f){status=n.name;break;}
        }
        renderer_.label(m,pad+15*s,pad+72*s,14.f*s,green,status);
        renderer_.label(m,pad+15*s,pad+93*s,13.f*s,sub,L"机器人 "+rateLabel(Mover::Robot)+L"    兔子 "+rateLabel(Mover::Rabbit));
        if(!assetNotice_.empty())renderer_.label(m,pad,pad+117*s,14.f*s,{1,.61f,.35f},assetNotice_);

        float x=menuX(w,s);
        panel(m,x-204*s,pad,194*s,32*s,bg);
        renderer_.label(m,x-192*s,pad+7*s,15*s,demoVisible_?green:paper,demoVisible_?L"收起演示提示 [F1]":L"演示提示 [F1]");
        panel(m,x,pad,194*s,32*s,bg);
        renderer_.label(m,x+12*s,pad+7*s,15.f*s,paper,menu_?L"关闭菜单  [Tab]":L"操作菜单  [Tab]");
        if(menu_) {
            auto rows=buttons();
            panel(m,x,pad+38*s,194*s,static_cast<float>(rows.size()*19+38)*s,bg);
            renderer_.label(m,x+11*s,pad+46*s,13.f*s,green,L"分形深度  "+std::to_wstring(depth_));
            panel(m,x+10*s,pad+64*s,174*s,s,line);
            for(std::size_t i=0;i<rows.size();++i) {
                float y=pad+(71+19*static_cast<float>(i))*s;
                if(rows[i].action==RobotSpeedRow||rows[i].action==RabbitSpeedRow){
                    Mover who=rows[i].action==RobotSpeedRow?Mover::Robot:Mover::Rabbit;
                    renderer_.label(m,x+12*s,y+s,13*s,paper,rows[i].label);
                    panel(m,x+86*s,y,24*s,17*s,line);panel(m,x+158*s,y,24*s,17*s,line);
                    renderer_.label(m,x+93*s,y,15*s,green,L"−");renderer_.label(m,x+165*s,y,15*s,green,L"+");
                    renderer_.label(m,x+115*s,y+s,13*s,paper,rateLabel(who));
                    continue;
                }
                if(rows[i].active)panel(m,x+6*s,y,182*s,17*s,line);
                renderer_.label(m,x+12*s,y+1*s,14.f*s,rows[i].active?green:paper,std::wstring(rows[i].active?L"● ":L"    ")+rows[i].label);
            }
        }
        if(w>460*s) {
            const auto hint=lens_.view==View::Overview?L"全图    橙点：机器人    白点：兔子    右键旋转    滚轮缩放":lens_.view==View::Free?L"方向键、PgUp / PgDn 移动相机    右键转向    Tab 菜单":
                L"WASD 移动    Q/E 转向    +/- 缩放    右键绕看    Tab 菜单";
            panel(m,pad,bottom-pad-31*s,std::min(float(w)-2*pad,552*s),31*s,bg);
            renderer_.label(m,pad+10*s,bottom-pad-25*s,14.f*s,paper,hint);
        }
        if((path_||patrolRouteVisible_)&&!inspection()){
            float y=bottom-pad-57*s;
            panel(m,pad,y,(path_&&patrolRouteVisible_?385.f:path_?256.f:137.f)*s,22*s,bg);
            if(path_)renderer_.label(m,pad+9*s,y+2*s,13*s,rabbitInk,L"兔子  实线：已走过  /  虚线：预测未来 4 秒");
            if(patrolRouteVisible_)renderer_.label(m,pad+(path_?262:9)*s,y+2*s,13*s,patrolInk,L"机器人：预设巡逻");
        }
        if(navVisible_&&!inspection()){
            float y=bottom-pad-(path_||patrolRouteVisible_?103:79)*s;
            const auto& f=motion_.follower;
            std::wstring title=L"黄色：追赶导航   ";
            if(motion_.mode!=Mode::Chase)title+=L"按 C 开始追赶";
            else if(motion_.chaseState==ChaseState::Caught)title+=L"已捕获";
            else if(f.waiting())title+=L"等待目标可达";
            else if(!f.initialized)title+=L"等待规划";
            else if(!f.route.complete())title+=L"前往可达替代点";
            else title+=f.expanded?L"A* 绕行":L"直线可达";
            panel(m,pad,y,263*s,42*s,bg);renderer_.label(m,pad+9*s,y+2*s,13*s,navInk,title);
            const bool chase=motion_.mode==Mode::Chase;
            auto why=std::string_view(chase?f.reason:"none");
            const wchar_t* note=why=="new goal"?L"初次规划":why=="target moved"?L"目标移动":
                why=="no progress"?L"前进受阻":why=="access opened"?L"通路恢复":
                why=="access recheck"?L"复查可达性":why=="none"?L"待命":L"路段受阻";
            renderer_.label(m,pad+9*s,y+22*s,12*s,paper,L"规划 "+std::to_wstring(chase?f.plans:0)+
                L" 次  ·  上次展开 "+std::to_wstring(chase?f.expanded:0)+L" 格  ·  "+note);
        }
        if(demoVisible_)drawDemoGuide(m,s);

        auto projection=identity();projection.m[0]=2.f/w;projection.m[5]=-2.f/h;
        projection.m[12]=-1;projection.m[13]=1;
        hud_.upload(m,GL_STREAM_DRAW);
        renderer_.begin(projection,{},false,false);
        glDisable(GL_DEPTH_TEST);glEnable(GL_BLEND);glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
        renderer_.draw(hud_,3);glDisable(GL_BLEND);glEnable(GL_DEPTH_TEST);
    }
    void click(double x,double y) {
        int ww,wh,fw,fh;
        glfwGetWindowSize(w_,&ww,&wh);glfwGetFramebufferSize(w_,&fw,&fh);
        if(!ww||!wh||!hudVisible_)return;
        x*=double(fw)/ww;y*=double(fh)/wh;
        const float s=uiScale(fw,fh),pad=14*s,mx=menuX(fw,s);
        if(x>=mx-204*s&&x<=mx-10*s&&y>=pad&&y<pad+32*s){action(DemoHints);return;}
        if(demoVisible_&&x>=pad&&x<pad+demoWidth*s&&y>=demoTop*s&&y<(demoTop+demoHeight)*s){
            const float dx=float((x-pad)/s),dy=float(y/s-demoTop);
            if(dx>=10&&dx<demoWidth-10&&dy>=demoListTop&&dy<demoListTop+demoSteps.size()*demoRowHeight){
                const int row=int((dy-demoListTop)/demoRowHeight);
                if(std::fmod(dy-demoListTop,demoRowHeight)<demoRowHeight-2)demoStep_=row;
            }
            if(dy>=446&&dy<470){
                if(dx>=12&&dx<106)action(DemoPrevious);
                else if(dx>=114&&dx<208)action(DemoNext);
                else if(dx>=216&&dx<318)action(DemoHints);
            }
            return;
        }
        if(x<mx||x>mx+194*s) return;
        if(y>=pad&&y<pad+32*s){action(Menu);return;}
        if(menu_&&y>=pad+71*s) {
            const auto rows=buttons();const auto row=static_cast<std::size_t>((y-pad-71*s)/(19*s));
            if(row<rows.size()&&std::fmod((y-pad)/s-71,19)<17){
                int cmd=rows[row].action;
                if(cmd==RobotSpeedRow||cmd==RabbitSpeedRow){
                    float dx=float((x-mx)/s);
                    if(dx>=86&&dx<110)action(cmd==RobotSpeedRow?RobotSlower:RabbitSlower);
                    if(dx>=158&&dx<182)action(cmd==RobotSpeedRow?RobotFaster:RabbitFaster);
                }else action(cmd);
            }
        }
    }
    void onKey(int key){
        switch(key){
        case GLFW_KEY_ESCAPE:action(Quit);break;
        case GLFW_KEY_F1:action(DemoHints);break;
        case GLFW_KEY_F2:action(DemoPrevious);break;
        case GLFW_KEY_F3:action(DemoNext);break;
        case GLFW_KEY_TAB:action(Menu);break; case GLFW_KEY_M:action(Manual);break;
        case GLFW_KEY_SPACE:action(Patrol);break; case GLFW_KEY_C:action(Chase);break;
        case GLFW_KEY_O:action(Skin);break;case GLFW_KEY_F:action(Wave);break;
        case GLFW_KEY_B:action(Path);break;case GLFW_KEY_G:action(Guides);break;case GLFW_KEY_V:action(Nav);break;
        case GLFW_KEY_Y:action(PatrolRoute);break;
        case GLFW_KEY_J:action(RobotSlower);break;case GLFW_KEY_K:action(RobotFaster);break;
        case GLFW_KEY_U:action(RabbitSlower);break;case GLFW_KEY_I:action(RabbitFaster);break;
        case GLFW_KEY_LEFT_BRACKET:action(DepthDown);break;case GLFW_KEY_RIGHT_BRACKET:action(DepthUp);break;
        case GLFW_KEY_L:action(Light);break;case GLFW_KEY_T:action(Texture);break;
        case GLFW_KEY_P:action(Pause);break;case GLFW_KEY_R:action(Reset);break;
        case GLFW_KEY_H:hudVisible_=!hudVisible_;break;
        case GLFW_KEY_1:action(RabbitView);break;case GLFW_KEY_2:lens_.view=View::Front;break;
        case GLFW_KEY_3:action(Side);break;case GLFW_KEY_4:action(Top);break;
        case GLFW_KEY_5:action(Free);break;case GLFW_KEY_6:action(Follow);break;
        case GLFW_KEY_7:action(Overview);break;case GLFW_KEY_N:action(TimeSwitch);break;
        }
    }
public:
    App(GLFWwindow* window,const Options& o,const fs::path& path,const fs::path& batmanPath):w_(window),motion_(world_,solids_,o.rabbitSeed),lens_(o.view),daylight_(o.night),depth_(o.depth),
        model_(o.model),path_(o.path),menu_(o.menu),hudVisible_(o.hud),light_(o.light),texture_(o.texture),arm_(o.arm) {
        std::string error;
        navVisible_=o.nav;patrolRouteVisible_=o.patrolRoute;
        demoVisible_=o.demoGuide;demoStep_=o.demoStep;
        if(o.freePose){
            freePos_=(*o.freePose)[0];Vec3 look=normalize((*o.freePose)[1]-freePos_);
            freeYaw_=std::atan2(look.x,look.z);freePitch_=std::clamp(std::asin(look.y),-1.44f,1.44f);
        }
        objLoaded_=robot_.load(path,error);
        if(!objLoaded_) {
            if(o.model==CharacterModel::Obj||!o.asset.empty()) throw std::runtime_error("Could not load robot OBJ: "+error);
            assetNotice_=L"OBJ 机器人不可用";
            std::cerr<<"OBJ unavailable; block robot remains active: "<<error<<'\n';
        } else std::cerr<<"Robot OBJ loaded: "<<path<<" ("<<robot_.triangleCount()<<" triangles)\n";
        batmanLoaded_=batman_.load(batmanPath,error);
        if(!batmanLoaded_) {
            if(o.model==CharacterModel::Batman)throw std::runtime_error("Could not load Batman OBJ: "+error);
            if(!assetNotice_.empty())assetNotice_+=L" / ";
            assetNotice_+=L"蝙蝠侠模型不可用";
            std::cerr<<"Batman unavailable: "<<error<<'\n';
        } else std::cerr<<"Batman OBJ loaded: "<<batmanPath<<" ("<<batman_.triangleCount()<<" triangles)\n";
        if(o.farmRun)motion_.reset(true);
        motion_.setMode(o.farmRun?Mode::Patrol:o.mode);
        if(o.twilight)action(TimeSwitch);
        if(o.orbitDegrees&&dynamicLens()) {
            lens_.overrideAngle=true;lens_.heading=std::remainder(*o.orbitDegrees,360.f)*pi/180;
            lens_.elevation=lens_.view==View::Follow?.34f:LensControls::defaultElevation;
        }
        horizon_.upload(buildHorizon(),GL_STATIC_DRAW);
        fringe_.upload(buildFringe(),GL_STATIC_DRAW);
        rebuildForest();buildOverlay();frameActors(0);
        Mesh sky;sky.tri({-1,-1,0},{3,-1,0},{-1,3,0},{1,1,1});
        sky_.upload(sky,GL_STATIC_DRAW);
        glfwSetWindowUserPointer(w_,this);
        glfwSetKeyCallback(w_,[](GLFWwindow* p,int key,int,int op,int){
            if(op==GLFW_PRESS)static_cast<App*>(glfwGetWindowUserPointer(p))->onKey(key);
        });
        glfwSetMouseButtonCallback(w_,[](GLFWwindow* p,int button,int op,int){
            auto& a=*static_cast<App*>(glfwGetWindowUserPointer(p));
            if(button==GLFW_MOUSE_BUTTON_RIGHT){
                a.dragging_=op==GLFW_PRESS;
                glfwGetCursorPos(p,&a.mouseX_,&a.mouseY_);
            }
            if(button==GLFW_MOUSE_BUTTON_LEFT&&op==GLFW_PRESS){double x,y;glfwGetCursorPos(p,&x,&y);a.click(x,y);}
        });
        glfwSetCursorPosCallback(w_,[](GLFWwindow* p,double x,double y){
            auto& a=*static_cast<App*>(glfwGetWindowUserPointer(p));
            if(!a.dragging_)return;
            const float dx=static_cast<float>(x-a.mouseX_)*.006f,dy=static_cast<float>(y-a.mouseY_)*.006f;
            a.mouseX_=x;a.mouseY_=y;
            if(a.lens_.view==View::Free){a.freeYaw_-=dx;a.freePitch_=std::clamp(a.freePitch_-dy,-1.44f,1.44f);}
            else a.lens_.orbit(dx,dy,a.composition_.heading(),a.composition_.pitch());
        });
        glfwSetScrollCallback(w_,[](GLFWwindow* p,double,double y){
            auto& a=*static_cast<App*>(glfwGetWindowUserPointer(p));
            if(a.lens_.view==View::Free)a.freePos_+=yawDir(a.freeYaw_)*static_cast<float>(y);
            else a.lens_.scroll(static_cast<float>(y));
        });
        glfwSetWindowFocusCallback(w_,[](GLFWwindow* p,int focused){if(!focused)static_cast<App*>(glfwGetWindowUserPointer(p))->dragging_=false;});
        glEnable(GL_DEPTH_TEST);
        glClearColor(.57f,.71f,.65f,1);
    }
    void tick(float dt,bool live,Vec3 input={}) {
        daylight_.advance(dt);
        if(live) {
            const auto key=[&](int k){return glfwGetKey(w_,k)==GLFW_PRESS?1.f:0.f;};
            const auto c=camera();
            Vec3 f=c.look-c.eye;f.y=0;f=normalize(f);
            if(length(f)<.1f)f=c.up;
            const Vec3 right=cross(f,{0,1,0});
            const int chord=int(key(GLFW_KEY_W))+2*int(key(GLFW_KEY_S))+4*int(key(GLFW_KEY_A))+8*int(key(GLFW_KEY_D));
            // An automatically orbiting lens must not steer a sustained key press.
            if(!dynamicLens()||chord!=heldMoveKeys_||dragging_)moveForward_=f;
            heldMoveKeys_=chord;
            input=moveForward_*(key(GLFW_KEY_W)-key(GLFW_KEY_S))+cross(moveForward_,{0,1,0})*(key(GLFW_KEY_D)-key(GLFW_KEY_A));
            if(length(input)>1)input=normalize(input);
            const float turn=key(GLFW_KEY_E)-key(GLFW_KEY_Q);
            if(length(input)>.01f||turn!=0){motion_.setMode(Mode::Manual);paused_=false;}
            turn_=std::remainder(turn_+turn*dt*1.9f,2*pi);
            if(length(input)>.01f&&turn==0) turn_=0;
            const float up=std::max(key(GLFW_KEY_EQUAL),key(GLFW_KEY_KP_ADD));
            const float down=std::max(key(GLFW_KEY_MINUS),key(GLFW_KEY_KP_SUBTRACT));
            const float requested=std::clamp(actorScale_*std::exp((up-down)*dt),.55f,1.55f);
            if(motion_.setScale(requested))actorScale_=requested;
            if(lens_.view==View::Free){
                Vec3 fly=f*(key(GLFW_KEY_UP)-key(GLFW_KEY_DOWN))+right*(key(GLFW_KEY_RIGHT)-key(GLFW_KEY_LEFT));
                fly.y=key(GLFW_KEY_PAGE_UP)-key(GLFW_KEY_PAGE_DOWN);
                freePos_+=fly*(4*dt);
                freePos_.y=std::clamp(freePos_.y,WorldMap::heightAt(std::clamp(freePos_.x,-64.f,64.f),std::clamp(freePos_.z,-64.f,64.f))+.32f,85.f);
            }
        }
        if(!paused_)motion_.update(dt,input);
        frameActors(dt);
        if(!inspection()){
            const auto c=camera();
            const auto target=lens_.view==View::Follow?SightTargets::Robot:SightTargets::Both;
            if(!c.ortho)for(size_t i=0;i<chunks_.size();++i){
                auto& part=chunks_[i];
                Vec3 a=c.eye,b=motion_.robot.position,d=target==SightTargets::Robot?b:motion_.rabbit.position;
                bool nearby=part.hi.x>=std::min({a.x,b.x,d.x})-1&&part.lo.x<=std::max({a.x,b.x,d.x})+1&&
                            part.hi.z>=std::min({a.z,b.z,d.z})-1&&part.lo.z<=std::max({a.z,b.z,d.z})+1;
                if(!nearby&&!activeFade_[i])continue;
                fades_[i].update(part.mesh,part.trees,{c.eye,c.look},subjects(),dt,target);
                activeFade_[i]=std::any_of(fades_[i].states.begin(),fades_[i].states.end(),[](auto s){return s.opacity<1.f;});
            }
        }
    }
    void draw(int w,int h,bool opaqueReference=false) {
        if(w<=0||h<=0)return;
        const bool inspect=inspection();
        const float night=daylight_.blend();
        const Color bg=(inspect?Color{.16f,.24f,.25f}:Color{.57f,.71f,.65f})*(1-night)+Color{.067f,.105f,.165f}*night;
        Color clear=(lens_.view==View::Overview?Color{.10f,.17f,.153f}*(1-.65f*night):bg);
        glClearColor(clear.x,clear.y,clear.z,1);
        glViewport(0,0,w,h);
        glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
        const auto c=camera();const float aspect=float(w)/h;
        float extent=c.extent/std::min(1.f,aspect);
        if(lens_.view==View::Overview){
            float wide=WorldMap::half*(std::abs(std::sin(lens_.overviewYaw))+std::abs(std::cos(lens_.overviewYaw)));
            extent=lens_.overviewSpan*std::max((wide+4)/aspect,wide*std::sin(lens_.overviewPitch)+6.f);
        }
        const auto projection=c.ortho?orthographic(extent*aspect,extent,.04f,350.f):
            perspective(2*std::atan(halfFovTangent(aspect)),aspect,.04f,
                        dynamicLens()?compositionFarPlane(composition_.frame(),subjects(),lens_.view==View::Follow):250.f);
        const auto vp=projection*lookAt(c.eye,c.look,c.up);
        std::vector<TreeDraw> transparent;
        renderer_.begin(vp,c.eye,light_,texture_,night,c.ortho&&!inspect);
        if(!inspect){
            if(!c.ortho) {
                glDepthMask(GL_FALSE);renderer_.draw(sky_,4);glDepthMask(GL_TRUE);
            }
            renderer_.draw(fringe_);
            if(!c.ortho)renderer_.draw(horizon_);
            const auto forward=normalize(c.look-c.eye);
            for(size_t i=0;i<chunks_.size();++i){
                auto& chunk=chunks_[i];if(!visible(chunk,vp))continue;
                if(c.ortho||opaqueReference||!activeFade_[i])renderer_.draw(chunkBuffers_[i]);
                else {
                    renderer_.opaqueForest(chunkBuffers_[i],chunk.trees,fades_[i]);
                    for(size_t j=0;j<chunk.trees.size();++j)if(fades_[i].states[j].opacity<1.f){
                        auto& t=chunk.trees[j];
                        transparent.push_back({&chunkBuffers_[i],t.first,t.last,fades_[i].states[j].opacity,dot((t.min+t.max)*.5f-c.eye,forward)});
                    }
                }
            }
        }
        Mesh shadow;
        const auto& a=motion_.robot;const auto& rabbit=motion_.rabbit;
        blob(shadow,a.position,.79f*actorScale_,.64f*actorScale_,.45f);
        blob(shadow,rabbit.position,.56f,.42f,.42f-std::min(.24f,rabbit.hop*.5f));
        shadow_.upload(shadow,GL_STREAM_DRAW);
        if(light_&&!inspect){
            glEnable(GL_BLEND);glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);glDepthMask(GL_FALSE);
            renderer_.draw(shadow_,2);glDepthMask(GL_TRUE);glDisable(GL_BLEND);
        }
        if(patrolRouteVisible_&&!inspect)renderer_.draw(route_,1);
        if(path_&&!inspect)drawPaths();
        if(navVisible_&&!inspect)drawNavigation();
        if(guidesVisible_&&!inspect){renderer_.draw(guides_,1,GL_LINES);renderer_.draw(points_,1);}
        auto& actors=actorMesh_;actors.vertices.clear();
        if(inspect) {
            Mesh pedestal;
            addBox(pedestal,{0,-.079f,0},{1.85f*actorScale_,.15f,1.85f*actorScale_},{.29f,.45f,.40f});
            appendMesh(actors,pedestal,translation(a.position)*rotationY(a.yaw+turn_));
        }
        const auto& character=model_==CharacterModel::Batman?batman_:robot_;
        character.draw(actors,translation(a.position)*rotationY(a.yaw+turn_)*scaling({actorScale_,actorScale_,actorScale_}),
                       model_!=CharacterModel::Block,a.gaitPhase,a.gaitStrength,arm_);
        if(!inspect)drawRabbit(actors,translation(rabbit.feet())*rotationY(rabbit.yaw));
        actors_.upload(actors,GL_STREAM_DRAW);renderer_.draw(actors_,5);
        renderer_.fadedTrees(transparent);
        if(hudVisible_)drawHud(w,h,vp);
    }
    void showcaseFrame(int frame) {
        constexpr int fps=24;
        if(frame==0){action(Reset);model_=CharacterModel::Block;path_=false;menu_=false;depth_=3;rebuildForest();}
        if(frame==2*fps){action(Manual);lens_.view=View::Front;}
        if(frame==4*fps){action(Skin);action(Wave);menu_=true;}
        if(frame==6*fps){lens_.view=View::Side;menu_=false;}
        if(frame==8*fps){action(Wave);lens_.view=View::Top;}
        if(frame==10*fps){action(Reset);lens_.view=View::Rabbit;depth_=1;rebuildForest();action(Manual);menu_=true;}
        if(frame==12*fps){depth_=4;rebuildForest();}
        if(frame==14*fps){action(Light);action(Texture);}
        if(frame==15*fps){action(Light);action(Texture);menu_=false;depth_=3;rebuildForest();}
        if(frame==16*fps){lens_.view=View::Top;path_=true;}
        if(frame==18*fps){action(Reset);lens_.view=View::Follow;path_=true;action(Chase);}
        if(frame==21*fps){lens_.view=View::Rabbit;lens_.heading=3.4f;lens_.elevation=0.53f;lens_.distance=7.9f;}
        if(frame==25*fps){lens_.view=View::Top;}
        if(lens_.view==View::Rabbit&&frame>=21*fps&&frame<25*fps)lens_.heading+=0.014f;
        tick(1.f/fps,false);
    }
    void showcaseLongFrame(int frame) {
        constexpr int fps=30;
        const float seconds=frame/float(fps);
        const auto at=[&](int t){return frame==t*fps;};
        const auto event=[&](const char* name){
            std::cerr<<"STORY_EVENT {\"event\":\""<<name<<"\",\"time\":"<<std::fixed<<std::setprecision(3)<<seconds<<"}\n";
        };
        const auto freeCamera=[&](Vec3 eye,Vec3 target){
            lens_.view=View::Free;freePos_=eye;
            const auto d=normalize(target-eye);freeYaw_=std::atan2(d.x,d.z);freePitch_=std::asin(d.y);
        };
        const auto scale=[&](float value){if(motion_.setScale(value))actorScale_=value;};
        Vec3 input;
        if(at(0)){
            if(!objLoaded_||!batmanLoaded_)throw std::runtime_error("The complete video needs both OBJ and Batman assets.");
            glfwGetWindowSize(w_,&showcaseWidth_,&showcaseHeight_);
            showcaseFarmCaught_=showcaseFreeCaught_=showcaseFarmGate_=false;
            recordingLayout_=true;
            action(Reset);model_=CharacterModel::Block;
            path_=patrolRouteVisible_=guidesVisible_=navVisible_=menu_=demoVisible_=false;
            hudVisible_=light_=texture_=true;daylight_=Daylight(false);lens_.select(View::Overview);
            if(depth_!=3){depth_=3;rebuildForest();}event("opening");
        }
        if(seconds<5)lens_.overviewYaw=.16f+.025f*seconds;
        if(at(5))action(Follow);

        // Inspect each model first, then show the three root transforms separately.
        if(at(15)){action(Reset);action(Manual);lens_.view=View::Front;event("models");}
        if(seconds>=15&&seconds<21)arm_=.95f*(.5f-.5f*std::cos((seconds-15)*pi/3));
        if(at(21)){lens_.view=View::Side;arm_=0;}
        if(seconds>=21&&seconds<27)input=point(.7f,0);
        if(at(27)){action(Reset);action(Manual);lens_.view=View::Top;}
        if(seconds>=27&&seconds<33)turn_=(seconds-27)*.40f;
        if(at(33)){model_=CharacterModel::Obj;turn_=0;lens_.view=View::Front;event("obj");}
        if(seconds>=33&&seconds<40){arm_=.95f*(.5f-.5f*std::cos((seconds-33)*pi/3.5f));turn_=.20f*std::sin(seconds-33);}
        if(at(40)){model_=CharacterModel::Batman;turn_=0;event("batman");}
        if(seconds>=40&&seconds<46){arm_=.95f*(.5f-.5f*std::cos((seconds-40)*pi/3));turn_=.28f*std::sin((seconds-40)*.6f);}
        if(at(46)){lens_.view=View::Side;arm_=turn_=0;}
        if(seconds>=46&&seconds<51)input=point(.7f,0);
        if(at(51)){
            action(Reset);action(Manual);
            freeCamera({-7,4,-9},{0,1,0});event("translation");
        }
        if(seconds>=51&&seconds<57)input=point(seconds<54?.65f:-.65f,0);
        if(seconds>=57&&seconds<63)turn_=(seconds-57)*2*pi/6;
        if(seconds>=63&&seconds<70){turn_=0;scale(1.f+.30f*std::sin((seconds-63)*pi/3.5f));}

        // All comparison shots keep one camera and change one rendering control.
        if(at(70)){action(Reset);action(Manual);paused_=true;model_=CharacterModel::Obj;
            freeCamera({-7,19,-11},{-23,1,-21});event("countryside");}
        if(at(80)){
            const Instance* tree=nullptr;float nearest=1e9f;
            for(const auto& i:world_.instances)if(i.kind==Prop::Pine&&world_.roads.distance(i.p)<8&&gap(i.p,{})>8){
                const float distance=gap(i.p,{});if(distance<nearest){nearest=distance;tree=&i;}}
            if(!tree)throw std::runtime_error("No roadside fractal tree for the storyboard.");
            const auto inward=normalize(xz(tree->p)*-1.f);
            freeCamera(tree->p+inward*11.f+Vec3{0,6,0},tree->p+Vec3{0,2.5f*tree->scale,0});
            depth_=1;rebuildForest();event("fractal_low");
        }
        if(at(86)){depth_=4;rebuildForest();event("fractal_high");}
        if(at(92)){depth_=3;rebuildForest();freeCamera({-7,19,-11},{-23,1,-21});}
        if(at(95)||at(98))action(Light);
        if(at(104)||at(107))action(Texture);
        if(at(110))action(TimeSwitch);

        // The cyan line and the robot use the same RoadEdge::at() samples.
        if(at(125)){daylight_=Daylight(false);action(Reset);model_=CharacterModel::Obj;
            lens_.select(View::Overview);patrolRouteVisible_=guidesVisible_=true;event("bezier");}
        if(at(136)){guidesVisible_=false;lens_.overviewSpan=.82f;}
        if(at(146))action(Follow);

        if(at(155)){patrolRouteVisible_=guidesVisible_=false;action(Manual);event("camera");}
        if(seconds>=155&&seconds<166){
            const float t=seconds-155;
            freeCamera({-10+4*std::sin(t*.14f),5,-12+3*std::cos(t*.14f)},{0,1,0});
        }
        if(at(161))menu_=true;
        if(at(166)){demoVisible_=true;demoStep_=5;}
        if(at(172)){demoVisible_=menu_=false;action(Follow);}
        if(seconds>=172&&seconds<178)lens_.orbit(.009f,0,composition_.heading(),composition_.pitch());
        if(at(178)){action(RabbitView);lens_.distance=6.7f;}

        if(at(185)){action(FarmRun);model_=CharacterModel::Batman;daylight_=Daylight(false);
            path_=navVisible_=patrolRouteVisible_=true;lens_.select(View::Overview);event("farm_start");}
        if(at(191))action(Follow);
        if(at(205))freeCamera({-7,19,-11},{-23,1,-21});
        if(at(214))action(RabbitView);
        if(at(224))action(Overview);
        if(at(231)){
            action(Reset);action(Manual);model_=CharacterModel::Batman;
            path_=navVisible_=true;patrolRouteVisible_=false;lens_.select(View::Overview);lens_.overviewSpan=.76f;
            motion_.adjustSpeed(Mover::Robot,-1);event("free_start");
        }
        if(at(235)){action(Chase);event("free_chase");}
        if(at(239)){motion_.adjustSpeed(Mover::Rabbit,1);event("rabbit_faster");}
        if(at(244)){motion_.adjustSpeed(Mover::Rabbit,-1);event("rabbit_normal");}
        if(at(257)){motion_.adjustSpeed(Mover::Robot,1);event("robot_normal");}
        if(at(250))action(RabbitView);
        if(at(267))action(Overview);

        if(at(275)){path_=navVisible_=patrolRouteVisible_=guidesVisible_=false;
            paused_=true;hudVisible_=false;arm_=turn_=0;lens_.view=View::Front;event("window_start");}
        if(at(280)||at(286)||at(292)){
            const int width=at(280)?showcaseWidth_/2:showcaseWidth_;
            const int height=at(286)?showcaseHeight_*2/3:showcaseHeight_;
            glfwSetWindowSize(w_,std::max(320,width),std::max(240,height));glfwPollEvents();
            int fw,fh;glfwGetFramebufferSize(w_,&fw,&fh);
            std::cerr<<"STORY_EVENT {\"event\":\"resize\",\"time\":"<<seconds<<",\"width\":"<<fw<<",\"height\":"<<fh<<"}\n";
        }
        if(at(299)){onKey(GLFW_KEY_ESCAPE);event("exit_requested");}

        const auto before=motion_.robot.position;
        const auto oldMode=motion_.mode;const auto oldState=motion_.chaseState;
        tick(1.f/fps,false,input);
        if(seconds>=185&&seconds<231){
            if(oldMode==Mode::Patrol&&motion_.mode==Mode::Chase)event("farm_chase");
            if(motion_.mode==Mode::Chase&&before.x< -19&&motion_.robot.position.x>=-19){
                showcaseFarmGate_=motion_.robot.position.z>=-26.5f&&motion_.robot.position.z<=-22.5f;
                if(showcaseFarmGate_)event("farm_gate");
            }
            if(oldState!=ChaseState::Caught&&motion_.chaseState==ChaseState::Caught){showcaseFarmCaught_=true;event("farm_caught");}
        }
        if(seconds>=235&&seconds<275&&oldState!=ChaseState::Caught&&motion_.chaseState==ChaseState::Caught){
            showcaseFreeCaught_=true;event("free_caught");
        }
    }
    void verifyShowcase()const {
        if(!showcaseFarmCaught_||!showcaseFreeCaught_||!showcaseFarmGate_||!glfwWindowShouldClose(w_))
            throw std::runtime_error("Storyboard incomplete: farmhouse gate/capture, free capture or clean exit missing.");
    }
    void log()const {
        const auto& a=motion_.robot;
        const char* const states[]={"wander","alert","flee","recover","caught"};
        float remaining=0;Vec3 prev=a.position;
        for(size_t i=motion_.follower.next;i<motion_.follower.route.points.size();++i){
            auto p=motion_.follower.route.points[i];remaining+=gap(prev,p);prev=p;
        }
        std::cerr<<std::fixed<<std::setprecision(3)<<"Mode: "<<motion_.status()
            <<"; speed robot="<<motion_.speedFactor(Mover::Robot)<<" rabbit="<<motion_.speedFactor(Mover::Rabbit)
            <<"; robot ("<<a.position.x<<", "<<a.position.z<<"); skin "<<modelName(model_)
            <<"; model triangles "<<[&](){Mesh m;(model_==CharacterModel::Batman?batman_:robot_).draw(m,identity(),model_!=CharacterModel::Block,0,0,0);return m.vertices.size()/3;}()
            <<"; depth "<<depth_<<"; rabbit ("<<motion_.rabbit.position.x<<", "<<motion_.rabbit.position.z<<")"
            <<"; rabbit state "<<states[static_cast<int>(motion_.bunny.state)]<<"; remaining "<<remaining
            <<"; plans "<<motion_.follower.plans<<"; last expanded "<<motion_.follower.expanded
            <<"; reason "<<motion_.follower.reason<<"; contacts "<<motion_.bumps
            <<"; fading trees "<<[&](){int n=0;for(auto& fade:fades_)for(auto s:fade.states)n+=s.opacity<1.f;return n;}()<<'\n';
    }
};
}

int main(int argc,char** argv) {
    try {
        if(argc==2&&(std::string(argv[1])=="--help"||std::string(argv[1])=="-h")){help();return 0;}
        const auto o=args(argc,argv);
        const auto asset=o.asset.empty()?exeDir(argv[0])/"assets"/"robot.obj":o.asset;
        Glfw glfw;Window window(o);App app(window.handle,o,asset,exeDir(argv[0])/"assets"/"batman.obj");
        std::cerr<<"OpenGL: "<<glGetString(GL_VERSION)<<" / "<<glGetString(GL_RENDERER)<<'\n';
        if(!o.capture.empty()) {
            if(o.showcaseAt)for(int i=0;i<=int(*o.showcaseAt*30);++i)app.showcaseLongFrame(i);
            else {
                const int count=static_cast<int>(std::lround(o.seconds*120));
                for(int i=0;i<count;++i)app.tick(1.f/120,false);
            }
            int w,h;glfwGetFramebufferSize(window.handle,&w,&h);
            if(w<=0||h<=0)throw std::runtime_error("Framebuffer is unavailable.");
            app.draw(w,h,o.opaqueReference);writePpm(o.capture,w,h);app.log();
            std::cerr<<"Saved "<<w<<'x'<<h<<" to "<<o.capture<<'\n';
        } else if(o.showcaseAudit){
            for(int i=0;i<300*30;++i)app.showcaseLongFrame(i);
            app.verifyShowcase();std::cout<<"PASS: 9000 storyboard frames, both captures, gate and normal exit\n";
        } else if(o.benchmark){
            for(int i=0;i<int(std::lround(o.seconds*120));++i)app.tick(1.f/120,false);
            int w,h;glfwGetFramebufferSize(window.handle,&w,&h);
            std::vector<double> ms;
            for(int i=-15;i<180;++i){
                double start=glfwGetTime();app.tick(1.f/60,false);app.draw(w,h);glFinish();
                if(i>=0)ms.push_back((glfwGetTime()-start)*1000);
            }
            std::sort(ms.begin(),ms.end());
            std::cerr<<"180 frames, "<<w<<"x"<<h<<", median "<<ms[89]<<" ms, p95 "<<ms[170]<<" ms (vsync off, GPU finished)\n";
            app.log();
        } else if(o.showcaseLong) {
#ifdef _WIN32
            _setmode(_fileno(stdout),_O_BINARY);
#endif
            int w,h;glfwGetFramebufferSize(window.handle,&w,&h);
            if(w<=0||h<=0)throw std::runtime_error("Framebuffer is unavailable.");
            for(int i=0;i<300*30;++i){
                app.showcaseLongFrame(i);
                int fw,fh;glfwGetFramebufferSize(window.handle,&fw,&fh);
                app.draw(fw,fh);writePpmCanvas(std::cout,fw,fh,w,h);
            }
            std::cout.flush();
            if(!std::cout)throw std::runtime_error("Showcase output stream closed.");
            app.verifyShowcase();
            app.log();
        } else if(o.showcase) {
#ifdef _WIN32
            _setmode(_fileno(stdout),_O_BINARY);
#endif
            int w,h;glfwGetFramebufferSize(window.handle,&w,&h);
            if(w<=0||h<=0)throw std::runtime_error("Framebuffer is unavailable.");
            for(int i=0;i<27*24;++i){app.showcaseFrame(i);app.draw(w,h);writePpm(std::cout,w,h);}
            std::cout.flush();
            if(!std::cout)throw std::runtime_error("Showcase output stream closed.");
            app.log();
        } else {
            double last=glfwGetTime(),reportStart=last;int reportFrames=0;
            while(!glfwWindowShouldClose(window.handle)){
                glfwPollEvents();
                const double now=glfwGetTime();const auto dt=static_cast<float>(std::clamp(now-last,0.0,.10));last=now;
                app.tick(dt,true);
                int w,h;glfwGetFramebufferSize(window.handle,&w,&h);
                if(w>0&&h>0){app.draw(w,h);glfwSwapBuffers(window.handle);}
                else glfwWaitEventsTimeout(.05);
                if(o.stats&&++reportFrames&&now-reportStart>=1){
                    std::cerr<<"Frame average "<<1000*(now-reportStart)/reportFrames<<" ms; ";app.log();
                    reportStart=now;reportFrames=0;
                }
            }
        }
        return 0;
    }catch(const std::exception& e){std::cerr<<"Forest Patrol: "<<e.what()<<'\n';return 1;}
}
