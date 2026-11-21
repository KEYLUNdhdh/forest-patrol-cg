#pragma once

#include <cmath>
#include <vector>

namespace fl {
constexpr float pi = 3.14159265358979323846f;

struct Vec3 { float x = 0, y = 0, z = 0; };
using Color = Vec3;
inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x+b.x,a.y+b.y,a.z+b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x-b.x,a.y-b.y,a.z-b.z}; }
inline Vec3 operator-(Vec3 a) { return {-a.x,-a.y,-a.z}; }
inline Vec3 operator*(Vec3 a, float f) { return {a.x*f,a.y*f,a.z*f}; }
inline Vec3 operator*(float f, Vec3 a) { return a*f; }
inline Vec3 operator/(Vec3 a, float f) { return a*(1.0f/f); }
inline Vec3& operator+=(Vec3& a, Vec3 b) { return a=a+b; }
inline float dot(Vec3 a, Vec3 b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
inline Vec3 cross(Vec3 a, Vec3 b) { return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x}; }
inline float length(Vec3 a) { return std::sqrt(dot(a,a)); }
inline Vec3 normalize(Vec3 a) { const float n=length(a); return n>1e-7f?a/n:Vec3{}; }

struct Mat4 { float m[16]{}; };
inline Mat4 identity() { Mat4 a; a.m[0]=a.m[5]=a.m[10]=a.m[15]=1; return a; }
inline Mat4 operator*(const Mat4& a,const Mat4& b) {
    Mat4 c;
    for (int col=0;col<4;++col) for (int row=0;row<4;++row)
        for (int k=0;k<4;++k) c.m[col*4+row]+=a.m[k*4+row]*b.m[col*4+k];
    return c;
}
inline Mat4 translation(Vec3 v) { auto m=identity(); m.m[12]=v.x;m.m[13]=v.y;m.m[14]=v.z;return m; }
inline Mat4 scaling(Vec3 v) { auto m=identity(); m.m[0]=v.x;m.m[5]=v.y;m.m[10]=v.z;return m; }
inline Mat4 rotationX(float a) { auto m=identity();float c=std::cos(a),s=std::sin(a);m.m[5]=m.m[10]=c;m.m[6]=s;m.m[9]=-s;return m; }
inline Mat4 rotationY(float a) { auto m=identity();float c=std::cos(a),s=std::sin(a);m.m[0]=m.m[10]=c;m.m[8]=s;m.m[2]=-s;return m; }
inline Mat4 rotationZ(float a) { auto m=identity();float c=std::cos(a),s=std::sin(a);m.m[0]=m.m[5]=c;m.m[1]=s;m.m[4]=-s;return m; }
inline Vec3 transformVector(const Mat4& m,Vec3 p) {
    return {m.m[0]*p.x+m.m[4]*p.y+m.m[8]*p.z,m.m[1]*p.x+m.m[5]*p.y+m.m[9]*p.z,m.m[2]*p.x+m.m[6]*p.y+m.m[10]*p.z};
}
inline Vec3 transformPoint(const Mat4& m,Vec3 p) {return transformVector(m,p)+Vec3{m.m[12],m.m[13],m.m[14]};}
inline Mat4 lookAt(Vec3 eye,Vec3 target,Vec3 up) {
    const Vec3 f=normalize(target-eye), r=normalize(cross(f,up)), u=cross(r,f);
    Mat4 m=identity();
    m.m[0]=r.x;m.m[4]=r.y;m.m[8]=r.z;m.m[12]=-dot(r,eye);
    m.m[1]=u.x;m.m[5]=u.y;m.m[9]=u.z;m.m[13]=-dot(u,eye);
    m.m[2]=-f.x;m.m[6]=-f.y;m.m[10]=-f.z;m.m[14]=dot(f,eye);
    return m;
}
inline Mat4 perspective(float fov,float aspect,float n,float f) {
    Mat4 m;float q=1/std::tan(fov/2);m.m[0]=q/aspect;m.m[5]=q;
    m.m[10]=(f+n)/(n-f);m.m[11]=-1;m.m[14]=2*f*n/(n-f);return m;
}
inline Mat4 orthographic(float x,float y,float n,float f) {
    Mat4 m=identity();m.m[0]=1/x;m.m[5]=1/y;m.m[10]=2/(n-f);m.m[14]=(f+n)/(n-f);return m;
}

struct Vertex { Vec3 pos,normal; Color color; float u=0,v=0,textured=0; };
struct Mesh {
    std::vector<Vertex> vertices;
    void tri(Vec3 a,Vec3 b,Vec3 c,Color color) {
        const Vec3 n=normalize(cross(b-a,c-a));
        if (dot(n,n)<0.5f) return;
        vertices.push_back({a,n,color});vertices.push_back({b,n,color});vertices.push_back({c,n,color});
    }
    void quad(Vec3 a,Vec3 b,Vec3 c,Vec3 d,Color color) { tri(a,b,c,color);tri(a,c,d,color); }
};
inline void addBox(Mesh& mesh,Vec3 c,Vec3 size,Color color) {
    const Vec3 h=size/2;
    Vec3 a=c+Vec3{-h.x,-h.y,-h.z},b=c+Vec3{h.x,-h.y,-h.z},d=c+Vec3{-h.x,h.y,-h.z},e=c+Vec3{h.x,h.y,-h.z};
    Vec3 p=a+Vec3{0,0,size.z},q=b+Vec3{0,0,size.z},s=d+Vec3{0,0,size.z},t=e+Vec3{0,0,size.z};
    mesh.quad(p,q,t,s,color);mesh.quad(b,a,d,e,color);mesh.quad(a,p,s,d,color);
    mesh.quad(q,b,e,t,color);mesh.quad(d,s,t,e,color);mesh.quad(a,b,q,p,color);
}
inline void addEllipsoid(Mesh& mesh,Vec3 c,Vec3 r,Color color,int slices=12,int rings=8) {
    const auto p=[&](int j,int i) {
        const float a=2*pi*i/slices,b=pi*j/rings;
        return c+Vec3{r.x*std::sin(b)*std::cos(a),r.y*std::cos(b),r.z*std::sin(b)*std::sin(a)};
    };
    for(int j=0;j<rings;++j) for(int i=0;i<slices;++i) {
        const Vec3 a=p(j,i),b=p(j,i+1),d=p(j+1,i),e=p(j+1,i+1);
        if(j>0) mesh.tri(a,b,d,color);
        if(j+1<rings) mesh.tri(b,e,d,color);
    }
}
inline void appendMesh(Mesh& dst,const Mesh& src,const Mat4& m) {
    // Cofactors are the inverse transpose up to a positive determinant factor.
    const Vec3 x={m.m[0],m.m[1],m.m[2]},y={m.m[4],m.m[5],m.m[6]},z={m.m[8],m.m[9],m.m[10]};
    Vec3 cx=cross(y,z),cy=cross(z,x),cz=cross(x,y);
    if(dot(x,cx)<0) { cx=-cx;cy=-cy;cz=-cz; }
    for(auto v:src.vertices) {
        v.pos=transformPoint(m,v.pos);
        v.normal=normalize(cx*v.normal.x+cy*v.normal.y+cz*v.normal.z);
        dst.vertices.push_back(v);
    }
}
}
