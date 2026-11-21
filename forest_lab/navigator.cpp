#include <algorithm>
#include "navigator.hpp"
#include <queue>
namespace fl {
namespace {
constexpr int n=2*WorldMap::half,count=n*n;
constexpr int dx[]={1,0,-1,0,1,-1,-1,1},dz[]={0,1,0,-1,1,1,-1,-1};
constexpr float diagonal=1.41421356237f;
Vec3 center(int i){return point(float(i%n)-63.5f,float(i/n)-63.5f);}
int cell(Vec3 p){auto axis=[](float x){return std::clamp(int(std::floor(x+64)),0,n-1);};return axis(p.z)*n+axis(p.x);}
float octile(int i,int j){int x=std::abs(i%n-j%n),z=std::abs(i/n-j/n);return float(std::max(x,z))+(diagonal-1)*std::min(x,z);}
}
void Navigator::prepare(float radius){
    if(gridRadius_==radius)return;
    walk_.assign(count,0);links_.assign(count,0);gridRadius_=radius;
    for(int i=0;i<count;++i)walk_[i]=solids_.canSweep(center(i),center(i),radius);
    for(int i=0;i<count;++i)if(walk_[i]){
        auto edge=[&](int d){
            int x=i%n+dx[d],z=i/n+dz[d];if(x<0||x>=n||z<0||z>=n)return false;
            int j=z*n+x;return walk_[j]&&solids_.canSweep(center(i),center(j),radius);
        };
        for(int d=0;d<4;++d)if(edge(d))links_[i]|=1<<d;
        for(int d=4;d<8;++d)if((links_[i]&(1<<(dx[d]>0?0:2)))&&(links_[i]&(1<<(dz[d]>0?1:3)))&&edge(d))links_[i]|=1<<d;
    }
}
PathResult Navigator::plan(Vec3 start,Vec3 goal,float r){
    start=xz(start);goal=xz(goal);PathResult result;
    if(!solids_.canSweep(start,start,r))return result;
    if(solids_.canSweep(start,goal,r)){
        result.status=gap(start,goal)<.025f?Reach::AlreadyThere:Reach::Success;result.points={goal};return result;
    }
    // Conservative radius bands avoid rebuilding the grid at every scale increment.
    prepare(std::ceil(r*16.f)/16.f);
    const bool validGoal=solids_.canSweep(goal,goal,r);
    int first=-1;float firstDist=1e10f;int a=cell(start),g=cell(goal);
    auto nearby=[&](int c,auto visit){for(int z=std::max(0,c/n-2);z<=std::min(n-1,c/n+2);++z)
        for(int x=std::max(0,c%n-2);x<=std::min(n-1,c%n+2);++x)visit(z*n+x);};
    nearby(a,[&](int i){float d=gap(start,center(i));if(walk_[i]&&d<firstDist&&solids_.canSweep(start,center(i),r)){first=i;firstDist=d;}});
    if(first<0)return result;
    std::vector<unsigned char> end(count,0),closed(count,0);
    if(validGoal)nearby(g,[&](int i){if(walk_[i]&&solids_.canSweep(center(i),goal,r))end[i]=1;});
    std::priority_queue<std::pair<float,int>> open;
    std::vector<float> cost(count,1e20f);std::vector<int> parent(count,-1);
    cost[first]=0;open.push({-octile(first,g),first});int best=first;
    result.status=validGoal?Reach::Unreachable:Reach::BlockedGoal;
    while(!open.empty()){
        int i=open.top().second;open.pop();if(closed[i])continue;
        closed[i]=1;++result.expanded;
        if(gap(center(i),goal)<gap(center(best),goal))best=i;
        if(end[i]){best=i;result.status=Reach::Success;break;}
        for(int d=0;d<8;++d)if(links_[i]&(1<<d)){
            int j=i+dx[d]+dz[d]*n;float next=cost[i]+(d<4?1.f:diagonal);
            if(next<cost[j]){cost[j]=next;parent[j]=i;open.push({-next-octile(j,g),j});}
        }
    }
    std::vector<Vec3> raw;
    for(int i=best;i>=0;i=parent[i])raw.push_back(center(i));
    std::reverse(raw.begin(),raw.end());if(result.complete())raw.push_back(goal);
    Vec3 from=start;
    for(size_t i=0;i<raw.size();){
        size_t j=i;while(j+1<raw.size()&&solids_.canSweep(from,raw[j+1],r))++j;
        result.points.push_back(raw[j]);from=raw[j];i=j+1;
    }
    return result;
}
}
