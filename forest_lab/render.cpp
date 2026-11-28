#include <windows.h>
#include "render.hpp"
#include "forest.hpp"
#include "tree_fade.hpp"
#include <algorithm>
#include <array>
#include <cstddef>
#include <fstream>
#include <stdexcept>
#include <unordered_map>

namespace fl {
namespace {
const char* vert=R"GLSL(#version 330 core
layout(location=0) in vec3 p;
layout(location=1) in vec3 n;
layout(location=2) in vec3 c;
layout(location=3) in vec3 material;
uniform mat4 vp;
uniform int style;
out vec3 world,normal,color,mat;
void main(){
    world=p; normal=n; color=c; mat=material;
    if(style==4){
        vec4 farPoint=inverse(vp)*vec4(p.xy,1,1);
        world=farPoint.xyz/farPoint.w;
        gl_Position=vec4(p.xy,0.99999,1);
    }else gl_Position=vp*vec4(p,1);
}
)GLSL";
const char* frag=R"GLSL(#version 330 core
in vec3 world,normal,color,mat;
uniform vec3 eye;
uniform bool lighting, useTexture;
uniform int style;
uniform sampler2D detail;
uniform sampler2D canopyShade;
uniform float shadeHalfExtent;
uniform sampler2D uiFont;
uniform float treeAlpha;
uniform float night;
uniform bool overview;
out vec4 outColor;
const vec3 haze=vec3(.85,.875,.805);
const vec3 sunlight=vec3(-.54,.74,-.40);
float hash2(vec2 p){vec3 p3=fract(vec3(p.xyx)*.1031);p3+=dot(p3,p3.yzx+33.33);return fract((p3.x+p3.y)*p3.z);}
float meadowNoise(vec2 p) {
    vec2 i=floor(p),t=fract(p); t=t*t*(3.-2.*t);
    return mix(mix(hash2(i),hash2(i+vec2(1,0)),t.x),
               mix(hash2(i+vec2(0,1)),hash2(i+1.),t.x),t.y);
}
void main(){
    if(style==1){outColor=vec4(color,1);return;}
    if(style==2){outColor=vec4(color,mat.z*mix(1.,.66,night));return;}
    if(style==3){outColor=vec4(color,mat.z>0.5?texture(uiFont,mat.xy).r:1.0);return;}
    if(style==4){
        vec3 ray=normalize(world-eye);
        vec3 sky=mix(vec3(.81,.91,.84),vec3(.30,.69,.87),smoothstep(-.028,.48,ray.y));
        float glow=pow(max(dot(ray,normalize(vec3(-.65,.21,-.73))),0.),10.);
        vec3 day=mix(sky,vec3(1.,.91,.72),.43*glow);
        vec2 cloudUV=ray.xz/(1.+max(0.,ray.y))*6.;
        float cloud=smoothstep(.64,.78,.72*meadowNoise(cloudUV)+.28*meadowNoise(2.8*cloudUV));
        day=mix(day,vec3(.97,.96,.88),cloud*.66*smoothstep(.03,.16,ray.y));
        vec3 dark=mix(vec3(.155,.226,.325),vec3(.042,.071,.16),smoothstep(-.03,.43,ray.y));
        vec3 moon=normalize(vec3(-.56,.32,-.76));
        float delta=length(ray-moon);
        dark+=vec3(.10,.15,.25)*exp(-delta*13.)+vec3(.69,.76,.75)*(1.-smoothstep(.026,.029,delta));
        // Direction-space star field: no screen-locked pattern when orbiting.
        vec2 p=ray.xz/(1.+max(ray.y,0.))*116.;
        vec2 tile=floor(p),local=fract(p)-vec2(.15+.7*hash2(tile+4.),.15+.7*hash2(tile+19.));
        float stars=step(.91,hash2(tile))*exp(-dot(local,local)*180.)*smoothstep(.04,.30,ray.y);
        dark+=vec3(.62,.72,.85)*stars;
        float dusk=4.*night*(1.-night);
        vec3 gradient=mix(day,dark,night)+vec3(.12,.038,-.032)*dusk*(1.-smoothstep(.02,.45,ray.y));
        outColor=vec4(gradient,1);return;
    }
    // The overhead eye is high above the clearing. Using its full slant
    // distance would put even the map centre inside the distant-ridge fog.
    float dist=overview?length(world.xz)*.21:length(eye-world);
    if(mat.z<-.5 && mat.z>-1.5){
        float morning=pow(max(dot(normalize(world-eye),normalize(vec3(-.65,.21,-.73))),0.),6.);
        vec3 air=mix(vec3(.68,.79,.79),vec3(.92,.86,.70),morning*.72);
        float mist=.10+.23*smoothstep(28.,66.,dist)+.14*(1.-smoothstep(.2,5.5,world.y));
        vec3 ridge=mix(color,air,mist);
        outColor=vec4(mix(ridge,ridge*vec3(.18,.27,.42),night),1);return;
    }
    vec3 base=color;
    vec2 groundMask=mat.z>.5?texture(canopyShade,world.xz/(2.*shadeHalfExtent)+.5).rg:vec2(0.);
    if(mat.z>.5)base=mix(base,vec3(.78,.624,.414),groundMask.g);
    if(useTexture && mat.z>0.5){
        float grain=texture(detail,mat.xy).r;
        // Soil and moss share the tile atlas but differ in grain and scale.
        // Keep the line of travel lower in contrast than the grassy shoulders.
        base*=(mat.z>1.5)?mix(.966,1.032,grain):mix(.91,1.058,grain);
    }
    vec3 result=base;
    if(lighting) {
        vec3 N=normalize(normal);
        vec3 L=normalize(sunlight);
        float sun=max(dot(N,L),0);
        vec3 ambient=mix(vec3(.48,.50,.51),vec3(.67,.73,.76),N.y*.5+.5);
        float spec=pow(max(dot(N,normalize(L+normalize(eye-world))),0),32);
        vec3 moonL=normalize(vec3(-.56,.32,-.76));
        vec3 moonlit=vec3(.22,.29,.39)+max(0.,dot(N,moonL))*vec3(.24,.32,.45);
        if(style==5){
            float edge=pow(1.-clamp(dot(N,normalize(eye-world)),0.,1.),2.);
            moonlit+=vec3(.13,.13,.11)+edge*vec3(.15,.22,.28);
        }
        result=base*mix(ambient+sun*vec3(.58,.49,.36),moonlit,night)+.023*spec*sun*(1.-night);
        if(mat.z>.5) {
            float pools=meadowNoise(world.xz*.20)+.32*meadowNoise(world.xz*.61);
            vec3 sunPatch=mix(vec3(.84,.92,.91),vec3(1.09,1.06,.95),smoothstep(.30,.98,pools));
            result*=(mat.z>1.5)?mix(vec3(1.),sunPatch,.56):sunPatch;
            float shade=groundMask.r;
            result*=mix(vec3(1.),vec3(.56,.69,.78),shade*(1.-.80*night));
        }
    }else result*=mix(vec3(1.),vec3(.35,.43,.56),night);
    if(mat.z<-1.5)result=mix(result,vec3(1.,.71,.28),night*.92);
    float fog=smoothstep(16.,98.,dist);
    vec3 fogColor=mix(vec3(.63,.76,.725),vec3(.112,.174,.255),night);
    outColor=vec4(mix(result,fogColor,fog*.88),treeAlpha);
}
)GLSL";

GLuint shader(GLenum type,const char* src) {
    GLuint id=glCreateShader(type);
    glShaderSource(id,1,&src,nullptr);glCompileShader(id);
    int ok=0;glGetShaderiv(id,GL_COMPILE_STATUS,&ok);
    if(!ok) {
        char log[4096]={};glGetShaderInfoLog(id,sizeof(log),nullptr,log);
        glDeleteShader(id);throw std::runtime_error(std::string("Shader compile: ")+log);
    }
    return id;
}
}

// Cache Chinese glyphs from the installed Windows UI font as grayscale.
struct Renderer::Font {
    static constexpr int cell=32, atlas=1024, cols=atlas/cell, capacity=cols*cols;
    struct Glyph {float u0,v0,u1,v1,advance;};
    GLuint texture=0;
    HDC dc=nullptr;
    HBITMAP bitmap=nullptr;
    HFONT handle=nullptr;
    HGDIOBJ oldBitmap=nullptr,oldFont=nullptr;
    void* pixels=nullptr;
    std::unordered_map<wchar_t,Glyph> glyphs;
    Font() {
        dc=CreateCompatibleDC(nullptr);
        BITMAPINFO info{};
        info.bmiHeader.biSize=sizeof(BITMAPINFOHEADER);
        info.bmiHeader.biWidth=cell;info.bmiHeader.biHeight=-cell;
        info.bmiHeader.biPlanes=1;info.bmiHeader.biBitCount=32;info.bmiHeader.biCompression=BI_RGB;
        if(dc)bitmap=CreateDIBSection(dc,&info,DIB_RGB_COLORS,&pixels,nullptr,0);
        handle=CreateFontW(-24,0,0,0,FW_MEDIUM,FALSE,FALSE,FALSE,GB2312_CHARSET,
                           OUT_DEFAULT_PRECIS,CLIP_DEFAULT_PRECIS,ANTIALIASED_QUALITY,
                           DEFAULT_PITCH|FF_DONTCARE,L"Microsoft YaHei UI");
        if(!dc||!bitmap||!pixels||!handle) {
            cleanup();
            throw std::runtime_error("Chinese UI font initialization failed.");
        }
        oldBitmap=SelectObject(dc,bitmap);oldFont=SelectObject(dc,handle);
        SetTextColor(dc,RGB(255,255,255));SetBkMode(dc,TRANSPARENT);
        std::vector<unsigned char> blank(atlas*atlas);
        glGenTextures(1,&texture);glActiveTexture(GL_TEXTURE1);glBindTexture(GL_TEXTURE_2D,texture);
        glTexImage2D(GL_TEXTURE_2D,0,GL_R8,atlas,atlas,0,GL_RED,GL_UNSIGNED_BYTE,blank.data());
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_S,GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_T,GL_CLAMP_TO_EDGE);
        glActiveTexture(GL_TEXTURE0);
    }
    ~Font(){if(texture)glDeleteTextures(1,&texture);cleanup();}
    void cleanup() {
        if(oldBitmap) SelectObject(dc,oldBitmap);
        if(oldFont) SelectObject(dc,oldFont);
        if(bitmap) DeleteObject(bitmap);
        if(handle) DeleteObject(handle);
        if(dc) DeleteDC(dc);
    }
    Glyph get(wchar_t ch) {
        const auto existing=glyphs.find(ch);
        if(existing!=glyphs.end())return existing->second;
        const auto i=static_cast<int>(glyphs.size());
        if(i>=capacity)throw std::runtime_error("Chinese UI font cache is full.");
        PatBlt(dc,0,0,cell,cell,BLACKNESS);
        TextOutW(dc,1,0,&ch,1);
        GdiFlush();
        SIZE size{};GetTextExtentPoint32W(dc,&ch,1,&size);
        const int x=cell*(i%cols),y=cell*(i/cols);
        std::array<unsigned char,cell*cell> data{};
        const auto* bgra=static_cast<const unsigned char*>(pixels);
        for(int p=0;p<cell*cell;++p)data[p]=bgra[p*4];
        glActiveTexture(GL_TEXTURE1);glBindTexture(GL_TEXTURE_2D,texture);
        glTexSubImage2D(GL_TEXTURE_2D,0,x,y,cell,cell,GL_RED,GL_UNSIGNED_BYTE,data.data());
        glActiveTexture(GL_TEXTURE0);
        Glyph g{float(x)/atlas,float(y)/atlas,float(x+cell)/atlas,float(y+cell)/atlas,float(std::max(1L,size.cx))};
        glyphs.emplace(ch,g);
        return g;
    }
};

Buffer::~Buffer(){ if(vbo_) glDeleteBuffers(1,&vbo_);if(vao_) glDeleteVertexArrays(1,&vao_); }
void Buffer::upload(const Mesh& data, GLenum usage) {
    if(!vao_){
        glGenVertexArrays(1,&vao_);glGenBuffers(1,&vbo_);
        glBindVertexArray(vao_);glBindBuffer(GL_ARRAY_BUFFER,vbo_);
        const std::size_t offsets[]={offsetof(Vertex,pos),offsetof(Vertex,normal),offsetof(Vertex,color),offsetof(Vertex,u)};
        for(GLuint i=0;i<4;++i) {
            glEnableVertexAttribArray(i);
            glVertexAttribPointer(i,3,GL_FLOAT,GL_FALSE,sizeof(Vertex),reinterpret_cast<const void*>(offsets[i]));
        }
    }
    count_=static_cast<GLsizei>(data.vertices.size());
    glBindBuffer(GL_ARRAY_BUFFER,vbo_);
    glBufferData(GL_ARRAY_BUFFER,data.vertices.size()*sizeof(Vertex),data.vertices.data(),usage);
}
void Buffer::draw(GLenum primitive) const {
    if(count_) { glBindVertexArray(vao_);glDrawArrays(primitive,0,count_); }
}
void Buffer::triangles(std::size_t first,std::size_t last) const{
    if(last>first){glBindVertexArray(vao_);glDrawArrays(GL_TRIANGLES,static_cast<GLint>(first),static_cast<GLsizei>(last-first));}
}
Renderer::Renderer():font_(std::make_unique<Font>()) {
    const auto v=shader(GL_VERTEX_SHADER,vert);
    GLuint f=0;
    try { f=shader(GL_FRAGMENT_SHADER,frag); } catch(...) {glDeleteShader(v);throw;}
    program_=glCreateProgram();
    glAttachShader(program_,v);glAttachShader(program_,f);glLinkProgram(program_);
    glDeleteShader(v);glDeleteShader(f);
    int ok=0;glGetProgramiv(program_,GL_LINK_STATUS,&ok);
    if(!ok) {
        char log[4096]={};glGetProgramInfoLog(program_,sizeof(log),nullptr,log);
        glDeleteProgram(program_);throw std::runtime_error(std::string("Shader link: ")+log);
    }
    vp_=glGetUniformLocation(program_,"vp");eye_=glGetUniformLocation(program_,"eye");
    style_=glGetUniformLocation(program_,"style");lit_=glGetUniformLocation(program_,"lighting");tex_=glGetUniformLocation(program_,"useTexture");
    glUseProgram(program_);glUniform1i(glGetUniformLocation(program_,"uiFont"),1);
    alpha_=glGetUniformLocation(program_,"treeAlpha");glUniform1f(alpha_,1.f);
    night_=glGetUniformLocation(program_,"night");
    map_=glGetUniformLocation(program_,"overview");
    glUniform1i(glGetUniformLocation(program_,"canopyShade"),2);
    glUniform1f(glGetUniformLocation(program_,"shadeHalfExtent"),GroundShade::halfExtent);
    std::array<unsigned char,64*64> pixels{};
    unsigned r=0xBDE32F1u;
    for(int y=0;y<64;++y) for(int x=0;x<64;++x) {
        r^=r<<13;r^=r>>17;r^=r<<5;
        float streak=std::sin(float((x/2)*11+y/7))*19;
        pixels[y*64+x]=static_cast<unsigned char>(141+(r%67)+streak);
    }
    glGenTextures(1,&grass_);glBindTexture(GL_TEXTURE_2D,grass_);
    glTexImage2D(GL_TEXTURE_2D,0,GL_R8,64,64,0,GL_RED,GL_UNSIGNED_BYTE,pixels.data());
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
    glGenerateMipmap(GL_TEXTURE_2D);
}
Renderer::~Renderer(){glDeleteTextures(1,&canopy_);glDeleteTextures(1,&grass_);glDeleteProgram(program_);}
void Renderer::setGroundShade(const GroundShade& shade) {
    if(!canopy_)glGenTextures(1,&canopy_);
    glActiveTexture(GL_TEXTURE2);glBindTexture(GL_TEXTURE_2D,canopy_);
    glTexImage2D(GL_TEXTURE_2D,0,GL_RG8,GroundShade::side,GroundShade::side,0,GL_RG,GL_UNSIGNED_BYTE,shade.rg.data());
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_S,GL_CLAMP_TO_BORDER);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_T,GL_CLAMP_TO_BORDER);
    glGenerateMipmap(GL_TEXTURE_2D);glActiveTexture(GL_TEXTURE0);
}
void Renderer::begin(const Mat4& vp,Vec3 eye,bool lighting,bool texture,float night,bool overview) {
    glUseProgram(program_);glUniformMatrix4fv(vp_,1,GL_FALSE,vp.m);glUniform3f(eye_,eye.x,eye.y,eye.z);
    glUniform1i(lit_,lighting);glUniform1i(tex_,texture);
    glUniform1f(night_,night);
    glUniform1i(map_,overview);
    glActiveTexture(GL_TEXTURE0);glBindTexture(GL_TEXTURE_2D,grass_);
}
void Renderer::draw(const Buffer& mesh,int style,GLenum primitive){glUniform1i(style_,style);mesh.draw(primitive);}
void Renderer::opaqueForest(const Buffer& mesh,const std::vector<TreeRange>& trees,const TreeFade& fade){
    glUniform1i(style_,0);
    std::size_t start=0;
    for(std::size_t i=0;i<trees.size();++i)if(fade.states[i].opacity<1.f){
        mesh.triangles(start,trees[i].first);start=trees[i].last;
    }
    mesh.triangles(start,mesh.count());
}
void Renderer::fadedTrees(const Buffer& mesh,const std::vector<TreeRange>& trees,const TreeFade& fade,Vec3 eye,Vec3 look){
    std::vector<TreeDraw> batch;
    Vec3 forward=normalize(look-eye);
    for(size_t i=0;i<trees.size();++i)if(fade.states[i].opacity<1.f){
        const auto& t=trees[i];batch.push_back({&mesh,t.first,t.last,fade.states[i].opacity,dot((t.min+t.max)*.5f-eye,forward)});}
    fadedTrees(batch);
}
void Renderer::fadedTrees(std::vector<TreeDraw>& batch){
    if(batch.empty())return;
    std::stable_sort(batch.begin(),batch.end(),[](auto& a,auto& b){return a.depth>b.depth;});
    // Each tree is one translucent shell. Find its front depth per sample,
    // then consume its stencil mark on the first equal-depth colour fragment.
    // Occluded leaves and duplicated/coplanar triangles cannot accumulate alpha.
    glUniform1i(style_,0);glEnable(GL_STENCIL_TEST);glStencilMask(0xff);
    glClearStencil(0);glClear(GL_STENCIL_BUFFER_BIT);
    glBlendFuncSeparate(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA,GL_ONE,GL_ONE_MINUS_SRC_ALPHA);
    int mark=0;
    for(auto& t:batch){
        if(++mark>255){glClear(GL_STENCIL_BUFFER_BIT);mark=1;}

        glDisable(GL_BLEND);glColorMask(GL_FALSE,GL_FALSE,GL_FALSE,GL_FALSE);
        glDepthFunc(GL_LESS);glDepthMask(GL_TRUE);
        glStencilFunc(GL_ALWAYS,mark,0xff);glStencilOp(GL_KEEP,GL_KEEP,GL_REPLACE);
        t.buffer->triangles(t.first,t.last);
        glColorMask(GL_TRUE,GL_TRUE,GL_TRUE,GL_TRUE);glDepthMask(GL_FALSE);glDepthFunc(GL_EQUAL);
        glStencilFunc(GL_EQUAL,mark,0xff);glStencilOp(GL_KEEP,GL_KEEP,GL_ZERO);
        glEnable(GL_BLEND);glUniform1f(alpha_,t.opacity);
        t.buffer->triangles(t.first,t.last);
    }
    glUniform1f(alpha_,1.f);glDisable(GL_BLEND);glDisable(GL_STENCIL_TEST);
    glDepthMask(GL_TRUE);glDepthFunc(GL_LESS);
}
void panel(Mesh& mesh,float x,float y,float w,float h,Color color) {
    mesh.quad({x,y,0},{x+w,y,0},{x+w,y+h,0},{x,y+h,0},color);
}
void Renderer::label(Mesh& mesh,float x,float y,float px,Color color,std::wstring_view label) {
    const float scale=px/24.f, span=scale*Font::cell;
    for(const auto ch:label) {
        const auto g=font_->get(ch);
        if(ch!=L' '){
            const Vertex a{{x,y,0},{},color,g.u0,g.v0,1},b{{x+span,y,0},{},color,g.u1,g.v0,1},
                         c{{x+span,y+span,0},{},color,g.u1,g.v1,1},d{{x,y+span,0},{},color,g.u0,g.v1,1};
            mesh.vertices.insert(mesh.vertices.end(),{a,b,c,a,c,d});
        }
        x+=g.advance*scale;
    }
}
void writePpm(const std::filesystem::path& file,int w,int h) {
    std::ofstream out(file,std::ios::binary);
    writePpm(out,w,h);
}
void writePpm(std::ostream& out,int w,int h) {
    std::vector<unsigned char> rgb(static_cast<std::size_t>(w)*h*3);
    glReadBuffer(GL_BACK);glPixelStorei(GL_PACK_ALIGNMENT,1);
    glReadPixels(0,0,w,h,GL_RGB,GL_UNSIGNED_BYTE,rgb.data());
    if(glGetError()!=GL_NO_ERROR) throw std::runtime_error("OpenGL framebuffer read failed.");
    out<<"P6\n"<<w<<' '<<h<<"\n255\n";
    for(int y=h-1;y>=0;--y) out.write(reinterpret_cast<const char*>(rgb.data()+std::size_t(y)*w*3),std::streamsize(w)*3);
    if(!out) throw std::runtime_error("Could not save framebuffer image.");
}
void writePpmCanvas(std::ostream& out,int w,int h,int canvasWidth,int canvasHeight) {
    if(w==canvasWidth&&h==canvasHeight){writePpm(out,w,h);return;}
    if(w<=0||h<=0||w>canvasWidth||h>canvasHeight)throw std::runtime_error("Framebuffer does not fit the recording canvas.");
    std::vector<unsigned char> rgb(static_cast<std::size_t>(w)*h*3),row(static_cast<std::size_t>(canvasWidth)*3,0);
    glReadBuffer(GL_BACK);glPixelStorei(GL_PACK_ALIGNMENT,1);
    glReadPixels(0,0,w,h,GL_RGB,GL_UNSIGNED_BYTE,rgb.data());
    if(glGetError()!=GL_NO_ERROR)throw std::runtime_error("OpenGL framebuffer read failed.");
    const int left=(canvasWidth-w)/2,top=(canvasHeight-h)/2;
    out<<"P6\n"<<canvasWidth<<' '<<canvasHeight<<"\n255\n";
    for(int y=0;y<canvasHeight;++y){
        std::fill(row.begin(),row.end(),0);
        if(y>=top&&y<top+h)std::copy_n(rgb.data()+std::size_t(h-1-(y-top))*w*3,std::size_t(w)*3,row.data()+left*3);
        out.write(reinterpret_cast<const char*>(row.data()),std::streamsize(row.size()));
    }
    if(!out)throw std::runtime_error("Could not save recording canvas.");
}
}
