#include "world/route_ground.hpp"

namespace SimulatorSandbox {

namespace world::routes {
void Ground::add(Face face) {
    double area=orient(face[0].point.xy(),face[1].point.xy(),face[2].point.xy());
    if(std::abs(area)<1e-12) return;
    if(area<0) std::swap(face[1],face[2]);
    auto [x0,y0]=bin(face[0].point.xy());
    int x1=x0,y1=y0;
    for(const auto& v:face) {
        const auto [x,y]=bin(v.point.xy());
        x0=std::min(x,x0); y0=std::min(y,y0);
        x1=std::max(x,x1); y1=std::max(y,y1);
    }
    const size_t id=triangles.size();
    triangles.push_back({face,{x0,y0}});
    for(int y=y0;y<=y1;++y) for(int x=x0;x<=x1;++x) index[{x,y}].push_back(id);
}

namespace {
Sample interpolate(const Face& face,XY p) {
    const auto& [a,b,c]=face;
    const auto u=b.point-a.point,v=c.point-a.point;
    const double area=orient(a.point.xy(),b.point.xy(),c.point.xy());
    const double s=orient(c.point.xy(),a.point.xy(),p)/area;
    const double t=orient(a.point.xy(),b.point.xy(),p)/area;
    const auto normal=unit(a.normal*(1-s-t)+b.normal*s+c.normal*t,unit(cross(u,v)));
    return {{p.x,p.y,a.point.z+s*u.z+t*v.z},normal};
}
}

std::optional<Sample> Ground::sample(XY p) const {
    const auto hit=index.find(bin(p));
    if(hit==index.end()) return {};
    for(auto id:hit->second) {
        const auto& f=triangles[id].face;
        if(orient(f[0].point.xy(),f[1].point.xy(),p)>=-1e-10 &&
           orient(f[1].point.xy(),f[2].point.xy(),p)>=-1e-10 &&
           orient(f[2].point.xy(),f[0].point.xy(),p)>=-1e-10) return interpolate(f,p);
    }
    return {};
}

Ground::Cut Ground::intersect(const Facet& ribbon,const Face& ground) {
    // Clip only the query triangle. Interpolate its height along clipped
    // edges, then compare both planes at identical XY coordinates.
    std::array<Vec,Cut::capacity> a{},b{};
    std::copy(ribbon.begin(),ribbon.end(),a.begin());
    int count=3;
    for(int i=0;i<3 && count;++i) {
        const auto p=ground[i].point.xy(),q=ground[(i+1)%3].point.xy();
        int n=0;
        auto prev=a[count-1];
        double d=orient(p,q,prev.xy());
        for(int j=0;j<count;++j) {
            const auto curr=a[j];
            const double e=orient(p,q,curr.xy());
            if((d<0 && e>0) || (d>0 && e<0)) b[n++]=prev+(curr-prev)*(d/(d-e));
            if(e>=0) b[n++]=curr;
            prev=curr;
            d=e;
        }
        count=n;
        a.swap(b);
    }
    Cut cut{};
    cut.count=count;
    for(int i=0;i<count;++i)
        cut.vertices[i]={a[i],interpolate(ground,a[i].xy()).point.z-a[i].z};
    return cut;
}
}

} // namespace SimulatorSandbox
