#pragma once
#include "geometry.hpp"
#include <algorithm>

namespace fl {
// Convert future ground positions into ribbons. The dash phase follows walked
// distance, so sample frequency and acceleration do not change dash spacing.
inline Mesh predictionLine(Vec3 from, const Vec3* samples, std::size_t count, Color color) {
    Mesh mesh;
    double arc=0;
    constexpr double period=.84,ink=.51;
    std::vector<double> walked;
    walked.reserve(count);
    for(std::size_t i=0; i<count; ++i) {
        const Vec3 to=samples[i],delta=to-from;
        const double len=std::hypot(delta.x,delta.z);
        bool revisits=false;
        // At 120 Hz, ordinary neighbouring samples are centimetres apart.
        // Only a return to a much older section of the walked path is a loop;
        // proximity to the immediately preceding samples is normal motion.
        for(std::size_t k=0;k<walked.size()&&arc+len-walked[k]>=2.4;++k) {
            const Vec3 d=to-samples[k];
            if(d.x*d.x+d.z*d.z<.18f*.18f){revisits=true;break;}
        }
        if(revisits)break;
        if(len>0) {
            for(double start=std::floor(arc/period)*period;start<arc+len;start+=period) {
                const double lo=std::max(arc,start),hi=std::min(arc+len,start+ink);
                if(hi>lo) {
                    Vec3 a=from+delta*float((lo-arc)/len),b=from+delta*float((hi-arc)/len);
                    const Vec3 flat=b-a;
                    const float distance=std::hypot(flat.x,flat.z);
                    if(distance>=.0001f) {
                        const Vec3 side=Vec3{-flat.z,0,flat.x}*(.085f/distance);
                        a.y+=.105f;b.y+=.105f;
                        mesh.quad(a+side,b+side,b-side,a-side,color);
                    }
                }
            }
            arc+=len;
        }
        walked.push_back(arc);
        from=to;
    }
    return mesh;
}
} // namespace fl
