#include "render.hpp"
#include "tree_fade.hpp"
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <array>
#include <iostream>
#include <stdexcept>

using namespace fl;
namespace {
constexpr int width=96,height=64;
const Color blue{0,0,1},red{1,0,0},green{0,1,0},white{1,1,1};
Color over(Color a,Color b,float opacity){return a*opacity+b*(1-opacity);}
void pixel(float x,Color want){
    unsigned char p[4]={};
    glReadPixels(int((x+1)*width*.5f),height/2,1,1,GL_RGBA,GL_UNSIGNED_BYTE,p);
    if(std::abs(p[0]-255*want.x)>3||std::abs(p[1]-255*want.y)>3||std::abs(p[2]-255*want.z)>3){
        std::cerr<<"x="<<x<<" actual="<<int(p[0])<<','<<int(p[1])<<','<<int(p[2])<<'\n';
        throw std::runtime_error("incorrect tree blend or depth");
    }
}
void verify(){
    Renderer renderer;Buffer forest,actors;Mesh mesh,actorMesh;
    std::vector<TreeRange> trees;TreeFade fade;
    auto tree=[&](float left,float right,float z,Color color){
        std::size_t begin=mesh.vertices.size();
        // Add matching surfaces twice, in addition to the back of each box.
        for(int i=0;i<2;++i)addBox(mesh,{(left+right)*.5f,0,z},{right-left,1.6f,.12f},color);
        trees.push_back({begin,mesh.vertices.size(),{left,-.8f,z-.06f},{right,.8f,z+.06f}});
    };
    tree(-.80f,.73f,.65f,red);    // stored near first, must blend far first
    tree(-.95f,.60f,0,green);
    tree(.46f,.96f,.95f,white);   // opaque foreground geometry
    fade.reset(3);fade.states[0].opacity=fade.states[1].opacity=.25f;
    forest.upload(mesh,GL_STATIC_DRAW);
    addBox(actorMesh,{-.24f,0,.33f},{.23f,.9f,.1f},white); // between two trees
    addBox(actorMesh,{.18f,0,1.2f},{.22f,.9f,.1f},white);  // before both
    actors.upload(actorMesh,GL_STATIC_DRAW);
    const Vec3 eye{0,0,3},look{};
    const auto vp=orthographic(1,1,.04f,10)*lookAt(eye,look,{0,1,0});
    glViewport(0,0,width,height);glEnable(GL_DEPTH_TEST);glClearColor(0,0,1,1);
    for(float alpha:{.25f,.625f,.999f,1.f}){
        fade.states[0].opacity=alpha;
        glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
        renderer.begin(vp,eye,false,false);
        renderer.opaqueForest(forest,trees,fade);renderer.draw(actors);
        renderer.fadedTrees(forest,trees,fade,eye,look);
        pixel(-.89f,over(green,blue,.25f));pixel(-.61f,over(red,over(green,blue,.25f),alpha));
        pixel(-.24f,over(red,white,alpha));pixel(.18f,white);pixel(.67f,white);pixel(.98f,blue);
        if(glGetError()!=GL_NO_ERROR)throw std::runtime_error("OpenGL error in fade pass");
    }
    // Same physical surface and pose throughout: check actual shader output,
    // not just the CPU transition weight. HUD colours must stay readable.
    std::array<unsigned char,4> previous{};
    for(int i=0;i<=20;++i){
        glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
        renderer.begin(vp,eye,true,true,i/20.f);
        renderer.draw(actors,5);
        std::array<unsigned char,4> value{};glReadPixels(57,32,1,1,GL_RGBA,GL_UNSIGNED_BYTE,value.data());
        if(i && (value[0]>previous[0]+1||std::abs(int(value[0])-int(previous[0]))>14))
            throw std::runtime_error("day-to-night render jumped or brightened");
        if(i==0 && value[0]<140)throw std::runtime_error("day fixture too dark");
        if(i==20 && (value[0]<45||value[0]>150))throw std::runtime_error("night fixture unreadable or unchanged");
        previous=value;
        glClear(GL_DEPTH_BUFFER_BIT);renderer.draw(actors,3);pixel(.18f,white);
    }
}
}
int main(){
    if(!glfwInit())return 1;
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR,3);glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR,3);
    glfwWindowHint(GLFW_OPENGL_PROFILE,GLFW_OPENGL_CORE_PROFILE);glfwWindowHint(GLFW_VISIBLE,GLFW_FALSE);
    glfwWindowHint(GLFW_SAMPLES,4);glfwWindowHint(GLFW_STENCIL_BITS,8);
    auto* win=glfwCreateWindow(width,height,"Tree fade render test",nullptr,nullptr);
    if(!win){glfwTerminate();return 1;}
    glfwMakeContextCurrent(win);
    int rc=0;
    try{
        if(!gladLoadGL((GLADloadfunc)glfwGetProcAddress))throw std::runtime_error("GLAD load failed");
        verify();
        std::cout<<"Verified multi-layer readback, depth, duplicate surfaces and opacity transitions.\n";
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';rc=1;}
    glfwDestroyWindow(win);glfwTerminate();return rc;
}
