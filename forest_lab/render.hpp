#pragma once
#include "geometry.hpp"
#include <glad/gl.h>
#include <filesystem>
#include <iosfwd>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace fl {
struct GroundShade;
struct TreeRange;
struct TreeFade;
class Buffer {
    GLuint vao_=0, vbo_=0;
    GLsizei count_=0;
public:
    Buffer()=default;
    Buffer(const Buffer&)=delete;
    Buffer& operator=(const Buffer&)=delete;
    ~Buffer();
    void upload(const Mesh& mesh, GLenum usage);
    void draw(GLenum primitive) const;
    void triangles(std::size_t first,std::size_t last) const;
    std::size_t count()const{return static_cast<std::size_t>(count_);}
};

struct TreeDraw {const Buffer* buffer;std::size_t first,last;float opacity,depth;};
class Renderer {
    struct Font;
    std::unique_ptr<Font> font_;
    GLuint program_=0, grass_=0, canopy_=0;
    GLint vp_, eye_, style_, lit_, tex_, alpha_, night_, map_;

public:
    Renderer();
    Renderer(const Renderer&)=delete;
    Renderer& operator=(const Renderer&)=delete;
    ~Renderer();
    void setGroundShade(const GroundShade&);
    void begin(const Mat4& vp, Vec3 eye, bool lighting, bool texture,float night=0,bool overview=false);
    void draw(const Buffer& mesh, int style=0, GLenum primitive=GL_TRIANGLES);
    void opaqueForest(const Buffer&,const std::vector<TreeRange>&,const TreeFade&);
    void fadedTrees(const Buffer&,const std::vector<TreeRange>&,const TreeFade&,Vec3 eye,Vec3 look);
    void fadedTrees(std::vector<TreeDraw>& trees);
    void label(Mesh&,float x,float y,float pixels,Color,std::wstring_view);
};

void panel(Mesh&,float x,float y,float w,float h,Color color);
void writePpm(const std::filesystem::path& file,int width,int height);
void writePpm(std::ostream& out,int width,int height);
void writePpmCanvas(std::ostream& out,int width,int height,int canvasWidth,int canvasHeight);
}
