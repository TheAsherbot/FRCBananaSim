
#include "Field/FieldSchema.h"
#include <nlohmann/json.hpp>
#include <fstream>
#include <sstream>
#include <cmath>
#include <cstdio>
#include <tuple>
#include <algorithm>
namespace FRCBananaSim::Field {
using nlohmann::json;
static glm::dvec3 Vec(const json& j, const char* k, glm::dvec3 d={0,0,0}) {
    if (!j.contains(k) || !j[k].is_array() || j[k].size()<3) return d;
    return {j[k][0].get<double>(), j[k][1].get<double>(), j[k][2].get<double>()};
}
static json VecJ(glm::dvec3 v){ return {v.x,v.y,v.z}; }
// --- Convex hull geometry -------------------------------------
// Incremental (beneath-beyond) hull. The previous brute-force
// supporting-plane hull merged coplanar triples into one
// plane and took the 2D hull of points within 1e-7*diag of
// it; on the hub covers - flat faces whose many vertices
// deviate ~1e-7 m (float32 GLB quantization) - that tolerance
// arbitrarily cut polygon vertices and left visible gaps in
// the preview (Hull 3 lost 40% of its surface area) even
// though the Jolt hull from the same vertices was fine.
// Beneath-beyond triangulates topologically, so near-coplanar
// vertices cannot open holes. The brute-force version stays
// as a fallback if the incremental result fails validation.
static std::vector<glm::dvec3> DedupePoints(
        const std::vector<glm::dvec3>& in,double eps){
    // Sort-based: a Generate selection can carry 60k vertices,
    // an O(n^2) scan would hang the editor.
    std::vector<glm::dvec3> sorted;
    sorted.reserve(in.size());
    for(auto&p:in)
        if(std::isfinite(p.x+p.y+p.z)) sorted.push_back(p);
    std::sort(sorted.begin(),sorted.end(),
        [](const glm::dvec3&a,const glm::dvec3&b){
            if(a.x!=b.x) return a.x<b.x;
            if(a.y!=b.y) return a.y<b.y;
            return a.z<b.z; });
    std::vector<glm::dvec3> out;
    for(auto&p:sorted)
        if(out.empty()||glm::length(p-out.back())>eps)
            out.push_back(p);
    return out;
}
// Farthest-point sampling down to cap, seeded with the axis
// extremes so the bounding box survives.
static std::vector<glm::dvec3> FarthestSample(
        const std::vector<glm::dvec3>& pts,size_t cap){
    if(pts.size()<=cap) return pts;
    std::vector<glm::dvec3> out;
    std::vector<char> taken(pts.size(),0);
    std::vector<double> dist(pts.size(),1e30);
    auto take=[&](size_t i){
        taken[i]=1; out.push_back(pts[i]);
        for(size_t k=0;k<pts.size();++k)
            if(!taken[k]) dist[k]=std::min(dist[k],
                glm::length(pts[k]-pts[i]));
    };
    for(int axis=0;axis<3;++axis)
        for(int s=0;s<2;++s){
            size_t best=0;
            for(size_t i=1;i<pts.size();++i)
                if(s?pts[i][axis]>pts[best][axis]
                    :pts[i][axis]<pts[best][axis]) best=i;
            if(!taken[best]) take(best);
        }
    while(out.size()<cap){
        size_t best=0; double bestD=-1;
        for(size_t i=0;i<pts.size();++i)
            if(!taken[i]&&dist[i]>bestD){
                bestD=dist[i]; best=i; }
        if(bestD<=0) break;
        take(best);
    }
    return out;
}
static std::vector<HullFace> BruteForceHullFaces(
        const std::vector<glm::dvec3>& pointsIn){
    std::vector<HullFace> faces;
    // Dedupe keeping a map back to caller indices: face
    // indices must address pointsIn, not the sorted copy.
    std::vector<std::pair<glm::dvec3,int>> tagged;
    for(size_t i=0;i<pointsIn.size();++i)
        if(std::isfinite(pointsIn[i].x+pointsIn[i].y+
                         pointsIn[i].z))
            tagged.push_back({pointsIn[i],(int)i});
    std::sort(tagged.begin(),tagged.end(),
        [](const auto&a,const auto&b){
            if(a.first.x!=b.first.x) return a.first.x<b.first.x;
            if(a.first.y!=b.first.y) return a.first.y<b.first.y;
            return a.first.z<b.first.z; });
    std::vector<glm::dvec3> pts;
    std::vector<int> origIndex;
    for(auto&[p,idx]:tagged)
        if(pts.empty()||glm::length(p-pts.back())>1e-9){
            pts.push_back(p); origIndex.push_back(idx); }
    size_t n=pts.size();
    if(n<4) return faces;
    glm::dvec3 mn=pts[0],mx=pts[0],centroid{0,0,0};
    for(auto&p:pts){ mn=glm::min(mn,p); mx=glm::max(mx,p);
                     centroid+=p; }
    centroid/=double(n);
    double diag=std::max(1e-12,glm::length(mx-mn));
    double eps=1e-9*diag+1e-12;
    struct Plane{ glm::dvec3 normal; double d; };
    std::vector<Plane> planes;
    for(size_t i=0;i<n;++i) for(size_t j=i+1;j<n;++j)
    for(size_t k=j+1;k<n;++k){
        glm::dvec3 cr=glm::cross(pts[j]-pts[i],pts[k]-pts[i]);
        double len=glm::length(cr);
        if(len<1e-14*diag*diag) continue; // collinear triple
        glm::dvec3 normal=cr/len;
        double d=glm::dot(normal,pts[i]);
        bool allBelow=true,allAbove=true;
        for(auto&p:pts){
            double s=glm::dot(normal,p)-d;
            if(s>eps) allBelow=false;
            if(s<-eps) allAbove=false;
            if(!allBelow&&!allAbove) break;
        }
        if(!allBelow&&!allAbove) continue;
        if(allAbove){ normal=-normal; d=-d; } // outward
        bool known=false;
        for(auto&pl:planes)
            if(glm::dot(pl.normal,normal)>1.0-1e-10&&
               std::abs(pl.d-d)<=1e-7*diag+1e-12){
                known=true; break; }
        if(!known) planes.push_back({normal,d});
    }
    if(planes.size()<4) return faces; // flat / degenerate
    double tol=1e-7*diag+1e-12;
    for(auto&pl:planes){
        // Boundary polygon: 2D convex hull of on-plane points.
        glm::dvec3 ref=std::abs(pl.normal.z)<0.9
            ?glm::dvec3{0,0,1}:glm::dvec3{1,0,0};
        glm::dvec3 u=glm::normalize(
            ref-pl.normal*glm::dot(ref,pl.normal));
        glm::dvec3 v=glm::cross(pl.normal,u); // u x v = normal
        struct P2{ double x,y; int idx; };
        std::vector<P2> p2;
        for(size_t i=0;i<n;++i)
            if(std::abs(glm::dot(pl.normal,pts[i])-pl.d)<=tol)
                p2.push_back({glm::dot(u,pts[i]),
                              glm::dot(v,pts[i]),(int)i});
        if(p2.size()<3) continue;
        std::sort(p2.begin(),p2.end(),[](const P2&a,const P2&b){
            return a.x!=b.x?a.x<b.x:a.y<b.y; });
        auto cross2=[](const P2&o,const P2&a,const P2&b){
            return (a.x-o.x)*(b.y-o.y)-(a.y-o.y)*(b.x-o.x); };
        std::vector<P2> lower,upper;
        for(auto&p:p2){
            while(lower.size()>=2&&
                  cross2(lower[lower.size()-2],
                         lower.back(),p)<=1e-15)
                lower.pop_back();
            lower.push_back(p);
        }
        for(int i=(int)p2.size()-1;i>=0;--i){
            auto&p=p2[i];
            while(upper.size()>=2&&
                  cross2(upper[upper.size()-2],
                         upper.back(),p)<=1e-15)
                upper.pop_back();
            upper.push_back(p);
        }
        // Concatenate without duplicating endpoints: CCW in
        // (u,v), which faces along +normal.
        std::vector<int> poly;
        for(auto&p:lower) poly.push_back(p.idx);
        for(size_t i=1;i+1<upper.size();++i)
            poly.push_back(upper[i].idx);
        if(poly.size()<3) continue;
        for(size_t i=1;i+1<poly.size();++i){
            HullFace f; f.v[0]=origIndex[poly[0]];
            f.v[1]=origIndex[poly[i]];
            f.v[2]=origIndex[poly[i+1]];
            f.normal=pl.normal; f.d=pl.d;
            faces.push_back(f);
        }
    }
    if(faces.size()<4) faces.clear();
    return faces;
}
std::vector<HullFace> ConvexHullFaces(
        const std::vector<glm::dvec3>& pointsIn){
    // Dedupe keeping a map back to caller indices.
    std::vector<std::pair<glm::dvec3,int>> tagged;
    for(size_t i=0;i<pointsIn.size();++i)
        if(std::isfinite(pointsIn[i].x+pointsIn[i].y+
                         pointsIn[i].z))
            tagged.push_back({pointsIn[i],(int)i});
    std::sort(tagged.begin(),tagged.end(),
        [](const auto&a,const auto&b){
            if(a.first.x!=b.first.x) return a.first.x<b.first.x;
            if(a.first.y!=b.first.y) return a.first.y<b.first.y;
            return a.first.z<b.first.z; });
    std::vector<glm::dvec3> pts;
    std::vector<int> origIndex;
    for(auto&[pt,idx]:tagged)
        if(pts.empty()||glm::length(pt-pts.back())>1e-9){
            pts.push_back(pt); origIndex.push_back(idx); }
    size_t n=pts.size();
    if(n<4) return {};
    glm::dvec3 mn=pts[0],mx=pts[0];
    for(auto&pt:pts){ mn=glm::min(mn,pt); mx=glm::max(mx,pt); }
    double diag=glm::length(mx-mn);
    if(diag<1e-12) return {};
    // Visibility epsilon: far below float32 vertex noise
    // (~1e-7 m on cover faces) so near-coplanar points still
    // triangulate instead of being treated as on-plane.
    double eps=1e-10*diag;
    // Initial tetrahedron from extreme points.
    size_t i0=0;
    for(size_t i=1;i<n;++i) if(pts[i].x<pts[i0].x) i0=i;
    size_t i1=i0; double best=-1;
    for(size_t i=0;i<n;++i){
        double d=glm::length(pts[i]-pts[i0]);
        if(d>best){ best=d; i1=i; } }
    size_t i2=i0; best=-1;
    for(size_t i=0;i<n;++i){
        double d=glm::length(glm::cross(pts[i]-pts[i0],
                                        pts[i1]-pts[i0]));
        if(d>best){ best=d; i2=i; } }
    glm::dvec3 tetN=glm::cross(pts[i1]-pts[i0],pts[i2]-pts[i0]);
    if(glm::length(tetN)<1e-14*diag*diag) return {};
    tetN=glm::normalize(tetN);
    size_t i3=i0; best=-1;
    for(size_t i=0;i<n;++i){
        double d=std::abs(glm::dot(pts[i]-pts[i0],tetN));
        if(d>best){ best=d; i3=i; } }
    if(best<=eps) return {}; // flat / degenerate
    // Interior reference: the seed tetrahedron centroid stays
    // inside the hull as it grows, so it orients every face.
    glm::dvec3 ref=(pts[i0]+pts[i1]+pts[i2]+pts[i3])*0.25;
    struct Tri{ size_t v[3]; };
    auto orient=[&](size_t a,size_t b,size_t c){
        glm::dvec3 nrm=glm::cross(pts[b]-pts[a],pts[c]-pts[a]);
        if(glm::dot(nrm,ref-pts[a])>0) return Tri{{a,c,b}};
        return Tri{{a,b,c}};
    };
    std::vector<Tri> tris;
    tris.push_back(orient(i0,i1,i2));
    tris.push_back(orient(i0,i3,i1));
    tris.push_back(orient(i1,i3,i2));
    tris.push_back(orient(i2,i3,i0));
    std::vector<char> used(n,0);
    used[i0]=used[i1]=used[i2]=used[i3]=1;
    std::vector<char> visible;
    for(size_t pi=0;pi<n;++pi){
        if(used[pi]) continue;
        visible.assign(tris.size(),0);
        bool anyVisible=false;
        for(size_t fi=0;fi<tris.size();++fi){
            auto&t=tris[fi];
            glm::dvec3 nrm=glm::cross(pts[t.v[1]]-pts[t.v[0]],
                                      pts[t.v[2]]-pts[t.v[0]]);
            double len=glm::length(nrm);
            if(len<1e-18) continue;
            if(glm::dot(nrm/len,pts[pi]-pts[t.v[0]])>eps){
                visible[fi]=1; anyVisible=true; }
        }
        if(!anyVisible) continue; // interior / coplanar point
        // Horizon: directed edges of visible faces whose
        // reverse edge is not also visible.
        std::map<std::pair<size_t,size_t>,int> edgeCount;
        for(size_t fi=0;fi<tris.size();++fi) if(visible[fi]){
            auto&t=tris[fi];
            for(int k=0;k<3;++k)
                edgeCount[{t.v[k],t.v[(k+1)%3]}]++;
        }
        std::vector<std::pair<size_t,size_t>> horizon;
        for(auto&[e,cnt]:edgeCount)
            if(!edgeCount.count({e.second,e.first}))
                horizon.push_back(e);
        std::vector<Tri> kept;
        kept.reserve(tris.size()+horizon.size());
        for(size_t fi=0;fi<tris.size();++fi)
            if(!visible[fi]) kept.push_back(tris[fi]);
        tris=std::move(kept);
        for(auto&e:horizon)
            tris.push_back(orient(e.first,e.second,pi));
    }
    std::vector<HullFace> faces;
    for(auto&t:tris){
        glm::dvec3 nrm=glm::cross(pts[t.v[1]]-pts[t.v[0]],
                                  pts[t.v[2]]-pts[t.v[0]]);
        double len=glm::length(nrm);
        if(len<1e-18) continue; // degenerate sliver
        HullFace f;
        for(int k=0;k<3;++k) f.v[k]=origIndex[t.v[k]];
        f.normal=nrm/len;
        f.d=glm::dot(f.normal,pts[t.v[0]]);
        faces.push_back(f);
    }
    // Validate: closed edge pairing and every point inside.
    // A numeric surprise falls back to the brute-force hull
    // rather than shipping a holed preview/picking surface.
    bool ok=faces.size()>=4;
    if(ok){
        std::map<std::pair<int,int>,int> edges;
        for(auto&f:faces) for(int k=0;k<3;++k)
            edges[{f.v[k],f.v[(k+1)%3]}]++;
        for(auto&[e,cnt]:edges)
            if(cnt!=1||edges.count({e.second,e.first})==0){
                ok=false; break; }
    }
    if(ok){
        double tol=1e-6*diag+1e-9;
        for(auto&pt:pts)
            if(HullSignedDistanceM(faces,pt)>tol){
                ok=false; break; }
    }
    if(!ok) return BruteForceHullFaces(pointsIn);
    return faces;
}
double HullVolumeM3(const std::vector<glm::dvec3>& points,
                    const std::vector<HullFace>& faces){
    double vol=0;
    for(auto&f:faces)
        vol+=glm::dot(points[f.v[0]],
                      glm::cross(points[f.v[1]],points[f.v[2]]));
    return std::abs(vol)/6.0;
}
double HullSignedDistanceM(const std::vector<HullFace>& faces,
                           glm::dvec3 p){
    double worst=-1e30;
    for(auto&f:faces)
        worst=std::max(worst,glm::dot(f.normal,p)-f.d);
    return worst;
}
bool HullContains(const std::vector<HullFace>& faces,glm::dvec3 p,
                  double epsM){
    return !faces.empty()&&
           HullSignedDistanceM(faces,p)<=epsM;
}
std::vector<glm::dvec3> SimplifyHullPoints(
        const std::vector<glm::dvec3>& pointsIn,size_t maxVerts,
        double tolM){
    if(maxVerts<4) maxVerts=4;
    auto pts=DedupePoints(pointsIn,1e-9);
    if(pts.size()<=4) return pts;
    if(tolM>0){
        // Vertex clustering on a tolM grid. The representative
        // is the cell point farthest from the cloud centroid,
        // NOT the cell centroid: centroids shrink the outline
        // inward by up to half a cell on every side, which
        // clipped cover corners and opened slits at the seams
        // between adjacent hull segments. Grow the cell only
        // while the cloud is still too big for the hull pass;
        // the tolerance is the floor, not something to blow
        // past on a small selection.
        double cell=tolM;
        for(int iter=0;iter<24;++iter){
            glm::dvec3 centroid{0,0,0};
            for(auto&p:pts) centroid+=p;
            centroid/=double(pts.size());
            std::map<std::tuple<long long,long long,long long>,
                     std::pair<glm::dvec3,double>> cells;
            for(auto&p:pts){
                auto key=std::make_tuple(
                    (long long)std::floor(p.x/cell),
                    (long long)std::floor(p.y/cell),
                    (long long)std::floor(p.z/cell));
                double d=glm::length(p-centroid);
                auto it=cells.find(key);
                if(it==cells.end()||d>it->second.second)
                    cells[key]={p,d};
            }
            pts.clear();
            for(auto&[k,e]:cells) pts.push_back(e.first);
            if(pts.size()<=1024) break;
            cell*=2.0;
        }
    }
    // Bound the brute-force hull pass (O(n^4) triples): a
    // dense exact-ish selection samples to a working set
    // first. 256 keeps it well under a frame of editor time.
    if(pts.size()>256) pts=FarthestSample(pts,256);
    // Keep only hull-extreme points (interior points of the
    // selection never shape the collider).
    auto faces=ConvexHullFaces(pts);
    if(!faces.empty()){
        std::vector<char> used(pts.size(),0);
        for(auto&f:faces) for(int k=0;k<3;++k) used[f.v[k]]=1;
        std::vector<glm::dvec3> extreme;
        for(size_t i=0;i<pts.size();++i)
            if(used[i]) extreme.push_back(pts[i]);
        if(extreme.size()>=4) pts=extreme;
    }
    if(pts.size()<=maxVerts) return pts;
    return FarthestSample(pts,maxVerts);
}
bool BuildHullCollider(const std::vector<glm::dvec3>& pointsNwu,
                       size_t maxVerts,double tolM,
                       double minThicknessM,Collider& out,
                       std::string& note){
    auto pts=DedupePoints(pointsNwu,1e-9);
    if(pts.size()<3){ note="too few points"; return false; }
    glm::dvec3 mn=pts[0],mx=pts[0],centroid{0,0,0};
    for(auto&p:pts){ mn=glm::min(mn,p); mx=glm::max(mx,p);
                     centroid+=p; }
    centroid/=double(pts.size());
    // Dominant normal from point covariance (smallest axis):
    // power iteration on (trace*I - cov) finds it without a
    // full eigensolver.
    double cov[3][3]={};
    for(auto&p:pts){
        glm::dvec3 d=p-centroid;
        double v[3]={d.x,d.y,d.z};
        for(int i=0;i<3;++i) for(int j=0;j<3;++j)
            cov[i][j]+=v[i]*v[j];
    }
    double tr=cov[0][0]+cov[1][1]+cov[2][2];
    glm::dvec3 normal{0,0,1};
    for(int iter=0;iter<64;++iter){
        glm::dvec3 next{
            tr*normal.x-(cov[0][0]*normal.x+cov[0][1]*normal.y+
                         cov[0][2]*normal.z),
            tr*normal.y-(cov[1][0]*normal.x+cov[1][1]*normal.y+
                         cov[1][2]*normal.z),
            tr*normal.z-(cov[2][0]*normal.x+cov[2][1]*normal.y+
                         cov[2][2]*normal.z)};
        double len=glm::length(next);
        if(len<1e-18) break;
        next/=len;
        if(glm::dot(next,normal)<0) next=-next;
        if(glm::length(next-normal)<1e-12){ normal=next; break; }
        normal=next;
    }
    double tMin=1e30,tMax=-1e30;
    for(auto&p:pts){
        double t=glm::dot(normal,p-centroid);
        tMin=std::min(tMin,t); tMax=std::max(tMax,t);
    }
    double thickness=tMax-tMin;
    bool extruded=false;
    if(thickness<minThicknessM){
        // Thin/flat cover: extrude the polygon both ways so
        // the hull is a real solid with the cover's outline.
        double grow=(minThicknessM-thickness)/2.0;
        std::vector<glm::dvec3> both;
        both.reserve(pts.size()*2);
        for(auto&p:pts) both.push_back(p+normal*grow);
        for(auto&p:pts) both.push_back(p-normal*grow);
        pts=both; extruded=true;
    }
    auto verts=SimplifyHullPoints(pts,maxVerts,tolM);
    auto faces=ConvexHullFaces(verts);
    if(faces.empty()||verts.size()<4){
        note="points do not form a 3D hull"; return false; }
    // Drop any vertex simplification left interior.
    {
        std::vector<char> used(verts.size(),0);
        for(auto&f:faces) for(int k=0;k<3;++k) used[f.v[k]]=1;
        std::vector<glm::dvec3> kept;
        for(size_t i=0;i<verts.size();++i)
            if(used[i]) kept.push_back(verts[i]);
        if(kept.size()>=4) verts=kept;
    }
    glm::dvec3 vmn=verts[0],vmx=verts[0];
    for(auto&p:verts){ vmn=glm::min(vmn,p); vmx=glm::max(vmx,p); }
    out=Collider{};
    out.shape="Hull";
    out.centerM=(vmn+vmx)*0.5;
    out.halfExtentsM=glm::max((vmx-vmn)*0.5,
                              glm::dvec3{0.005,0.005,0.005});
    out.hullVerticesM.reserve(verts.size());
    for(auto&p:verts) out.hullVerticesM.push_back(p-out.centerM);
    char buf[160];
    std::snprintf(buf,sizeof(buf),
        "convex hull, %zu vertices%s, tol %.0f mm",
        verts.size(),
        extruded?", flat cover extruded to thickness":"",
        tolM*1000.0);
    note=buf;
    return true;
}
namespace {
// Largest-eigenvector (principal axis) of the point cloud.
glm::dvec3 PrincipalAxis(const std::vector<glm::dvec3>& pts,
                         glm::dvec3 centroid){
    double cov[3][3]={};
    for(auto&p:pts){
        glm::dvec3 d=p-centroid;
        double v[3]={d.x,d.y,d.z};
        for(int i=0;i<3;++i) for(int j=0;j<3;++j)
            cov[i][j]+=v[i]*v[j];
    }
    // Power iteration from each axis seed, keep the largest
    // Rayleigh quotient: a single seed can sit exactly on a
    // minor eigenvector for symmetric clouds (an arc sheet
    // seeded on +X never rotates toward its width axis).
    glm::dvec3 best{1,0,0}; double bestQ=-1;
    for(int seed=0;seed<3;++seed){
        glm::dvec3 axis{0,0,0}; axis[seed]=1;
        for(int iter=0;iter<64;++iter){
            glm::dvec3 next{
                cov[0][0]*axis.x+cov[0][1]*axis.y+cov[0][2]*axis.z,
                cov[1][0]*axis.x+cov[1][1]*axis.y+cov[1][2]*axis.z,
                cov[2][0]*axis.x+cov[2][1]*axis.y+cov[2][2]*axis.z};
            double len=glm::length(next);
            if(len<1e-18) break;
            next/=len;
            if(glm::dot(next,axis)<0) next=-next;
            if(glm::length(next-axis)<1e-12){ axis=next; break; }
            axis=next;
        }
        glm::dvec3 ca{
            cov[0][0]*axis.x+cov[0][1]*axis.y+cov[0][2]*axis.z,
            cov[1][0]*axis.x+cov[1][1]*axis.y+cov[1][2]*axis.z,
            cov[2][0]*axis.x+cov[2][1]*axis.y+cov[2][2]*axis.z};
        double q=glm::dot(axis,ca);
        if(q>bestQ){ bestQ=q; best=axis; }
    }
    return best;
}
double HullColliderVolume(const Collider& c){
    auto faces=ConvexHullFaces(c.hullVerticesM);
    return faces.empty()?0.0:HullVolumeM3(c.hullVerticesM,faces);
}
bool DecomposeRecursive(const std::vector<glm::dvec3>& points,
                        size_t maxParts,size_t maxVerts,
                        double tolM,double minThicknessM,
                        std::vector<Collider>& out){
    Collider single; std::string note;
    if(!BuildHullCollider(points,maxVerts,tolM,
                          minThicknessM,single,note))
        return false;
    double singleVol=HullColliderVolume(single);
    if(maxParts<2||points.size()<24||singleVol<=0){
        out={single}; return true;
    }
    glm::dvec3 centroid{0,0,0};
    for(auto&p:points) centroid+=p;
    centroid/=double(points.size());
    glm::dvec3 axis=PrincipalAxis(points,centroid);
    std::vector<double> proj;
    proj.reserve(points.size());
    for(auto&p:points) proj.push_back(glm::dot(p-centroid,axis));
    std::vector<double> sorted=proj;
    std::sort(sorted.begin(),sorted.end());
    double median=sorted[sorted.size()/2];
    double extent=sorted.back()-sorted.front();
    if(extent<1e-9){ out={single}; return true; }
    // Overlap band: seam points belong to both parts, so the
    // compound has no slit where the parts meet.
    double band=std::max(tolM,0.03*extent);
    std::vector<glm::dvec3> left,right;
    for(size_t i=0;i<points.size();++i){
        if(proj[i]<=median+band) left.push_back(points[i]);
        if(proj[i]>=median-band) right.push_back(points[i]);
    }
    if(left.size()<12||right.size()<12||
       left.size()>=points.size()||right.size()>=points.size()){
        out={single}; return true;
    }
    std::vector<Collider> lp,rp;
    if(!DecomposeRecursive(left,maxParts/2,maxVerts,tolM,
                           minThicknessM,lp)||
       !DecomposeRecursive(right,maxParts-maxParts/2,maxVerts,
                           tolM,minThicknessM,rp)){
        out={single}; return true;
    }
    double partsVol=0;
    for(auto&c:lp) partsVol+=HullColliderVolume(c);
    for(auto&c:rp) partsVol+=HullColliderVolume(c);
    // Keep the split only for a real concavity win; a convex
    // selection stays one hull (no compound clutter).
    if(partsVol>=0.88*singleVol){ out={single}; return true; }
    out=lp;
    out.insert(out.end(),rp.begin(),rp.end());
    return true;
}
} // namespace
bool BuildHullDecomposition(
        const std::vector<glm::dvec3>& pointsNwu,size_t maxParts,
        size_t maxVertsPerPart,double tolM,
        double minThicknessM,std::vector<Collider>& out,
        std::string& note){
    out.clear();
    if(maxParts<1) maxParts=1;
    if(!DecomposeRecursive(pointsNwu,maxParts,
                           maxVertsPerPart,tolM,
                           minThicknessM,out)||out.empty()){
        note="points do not form a 3D hull";
        return false;
    }
    char buf[160];
    std::snprintf(buf,sizeof(buf),
        "convex decomposition, %zu hull part%s, tol %.0f mm",
        out.size(),out.size()==1?"":"s",tolM*1000.0);
    note=buf;
    return true;
}
// --- Compound colliders + Hull Simplifier ---------------------
namespace {
std::vector<std::vector<glm::dvec3>> LocalHullParts(
        const Collider& c){
    if(c.shape=="Compound") return c.subHullsM;
    if(c.shape=="Hull"&&c.hullVerticesM.size()>=4)
        return {c.hullVerticesM};
    return {};
}
double PartVolume(const std::vector<glm::dvec3>& verts){
    auto faces=ConvexHullFaces(verts);
    return faces.empty()?0.0:HullVolumeM3(verts,faces);
}
double PartArea(const std::vector<glm::dvec3>& verts){
    double area=0;
    for(auto&f:ConvexHullFaces(verts))
        area+=0.5*glm::length(glm::cross(
            verts[f.v[1]]-verts[f.v[0]],
            verts[f.v[2]]-verts[f.v[0]]));
    return area;
}
// Keep only vertices the hull surface actually uses.
std::vector<glm::dvec3> ExtremeOnly(
        const std::vector<glm::dvec3>& verts){
    auto faces=ConvexHullFaces(verts);
    if(faces.empty()) return verts;
    std::vector<char> used(verts.size(),0);
    for(auto&f:faces) for(int k=0;k<3;++k) used[f.v[k]]=1;
    std::vector<glm::dvec3> out;
    for(size_t i=0;i<verts.size();++i)
        if(used[i]) out.push_back(verts[i]);
    return out.size()>=4?out:verts;
}
// Simplify one hull part. Greedy vertex removal: a vertex
// goes when removing it moves the surface by <= tolM, or
// its incident faces are near-coplanar (within the angle)
// and the move is small; the vertex cap forces the
// cheapest removals past that. maxErr tracks the worst
// surface move actually taken.
std::vector<glm::dvec3> SimplifyPart(
        std::vector<glm::dvec3> verts,
        const HullSimplifyParams& prm,double& maxErrM){
    double tolM=std::max(0.0,prm.toleranceMm)/1000.0;
    double clusterM=std::max(tolM,
        std::max(0.0,prm.minEdgeMm)/1000.0);
    size_t cap=prm.maxVerticesPerPart>0
        ?(size_t)prm.maxVerticesPerPart:128;
    cap=std::clamp<size_t>(cap,4,128);
    verts=DedupePoints(verts,1e-9);
    if(clusterM>0&&verts.size()>4)
        verts=SimplifyHullPoints(verts,128,clusterM);
    verts=ExtremeOnly(verts);
    const double cosCoplanar=std::cos(
        std::clamp(prm.coplanarAngleDeg,0.0,90.0)*
        3.14159265358979/180.0);
    while(verts.size()>4){
        auto faces=ConvexHullFaces(verts);
        if(faces.empty()) break;
        double volBefore=HullVolumeM3(verts,faces);
        int bestIdx=-1; double bestErr=1e30; bool bestOk=false;
        for(size_t i=0;i<verts.size();++i){
            // Incident-face normal spread at this vertex.
            glm::dvec3 n0{0,0,0}; double minDot=1.0; bool first=true;
            for(auto&f:faces){
                if(f.v[0]!=(int)i&&f.v[1]!=(int)i&&
                   f.v[2]!=(int)i) continue;
                if(first){ n0=f.normal; first=false; }
                else minDot=std::min(minDot,
                                     glm::dot(n0,f.normal));
            }
            std::vector<glm::dvec3> trial;
            trial.reserve(verts.size()-1);
            for(size_t k=0;k<verts.size();++k)
                if(k!=i) trial.push_back(verts[k]);
            auto tf=ConvexHullFaces(trial);
            if(tf.empty()) continue;
            double err=std::max(0.0,
                HullSignedDistanceM(tf,verts[i]));
            double volAfter=HullVolumeM3(trial,tf);
            // Volume guard: removal must not collapse the
            // part (a thin cover losing its thickness).
            if(volAfter<0.5*volBefore) continue;
            bool ok=err<=tolM||
                (minDot>=cosCoplanar&&
                 err<=std::max(tolM,0.002));
            if((ok&&!bestOk)||
               (ok==bestOk&&err<bestErr)){
                bestIdx=(int)i; bestErr=err; bestOk=ok;
            }
        }
        if(bestIdx<0) break;
        if(!bestOk&&verts.size()<=cap) break;
        maxErrM=std::max(maxErrM,bestErr);
        verts.erase(verts.begin()+bestIdx);
        verts=ExtremeOnly(verts);
    }
    if(verts.size()>cap)
        verts=ExtremeOnly(SimplifyHullPoints(verts,cap,tolM));
    return verts;
}
} // namespace
size_t ColliderHullPartCount(const Collider& c){
    return LocalHullParts(c).size();
}
double ColliderVolumeM3(const Collider& c){
    auto parts=LocalHullParts(c);
    if(!parts.empty()){
        double v=0; for(auto&p:parts) v+=PartVolume(p);
        return v;
    }
    glm::dvec3 h=glm::max(c.halfExtentsM,glm::dvec3{0,0,0});
    if(c.shape=="Wedge"||c.shape=="Ramp")
        return 4.0*h.x*h.y*h.z;
    if(c.shape=="Cylinder"||c.shape=="Bar"){
        double r=c.radiusM>0?c.radiusM:std::max(h.x,h.y);
        double hh=c.halfHeightM>0?c.halfHeightM:h.z;
        return 3.14159265358979*r*r*2*hh;
    }
    if(c.shape=="Sphere"){
        double r=c.radiusM>0?c.radiusM:
            std::max({h.x,h.y,h.z});
        return 4.0/3.0*3.14159265358979*r*r*r;
    }
    return 8.0*h.x*h.y*h.z;
}
Collider MakeCompoundCollider(
        const std::vector<Collider>& pieces,
        const std::string& name){
    if(pieces.empty()) return Collider{};
    if(pieces.size()==1){
        Collider c=pieces[0];
        if(!name.empty()) c.name=name;
        c.group.clear();
        return c;
    }
    // World vertices per piece (a piece may itself be a
    // Compound: flatten its parts in).
    std::vector<std::vector<glm::dvec3>> worldParts;
    glm::dvec3 mn{1e30,1e30,1e30},mx{-1e30,-1e30,-1e30};
    for(auto&piece:pieces){
        glm::dmat3 rot=ColliderRotationDeg(piece);
        auto parts=LocalHullParts(piece);
        if(parts.empty()){
            // Non-hull piece (box/wedge/...): its corners
            // as one hull part, exact for box/wedge.
            glm::dvec3 h=glm::max(piece.halfExtentsM,
                glm::dvec3{0.005,0.005,0.005});
            std::vector<glm::dvec3> corners;
            if(piece.shape=="Wedge"||piece.shape=="Ramp")
                corners={{-h.x,-h.y,-h.z},{h.x,-h.y,-h.z},
                    {h.x,h.y,-h.z},{-h.x,h.y,-h.z},
                    {h.x,-h.y,h.z},{h.x,h.y,h.z}};
            else
                for(int k=0;k<8;++k)
                    corners.push_back({k&1?h.x:-h.x,
                        k&2?h.y:-h.y,k&4?h.z:-h.z});
            parts={corners};
        }
        for(auto&part:parts){
            std::vector<glm::dvec3> world;
            for(auto&v:part){
                glm::dvec3 w=piece.centerM+rot*v;
                world.push_back(w);
                mn=glm::min(mn,w); mx=glm::max(mx,w);
            }
            if(world.size()>=4) worldParts.push_back(world);
        }
    }
    Collider out;
    out.name=name.empty()?pieces[0].name:name;
    out.material=pieces[0].material;
    out.centerM=(mn+mx)*0.5;
    out.halfExtentsM=glm::max((mx-mn)*0.5,
                              glm::dvec3{0.005,0.005,0.005});
    if(worldParts.size()==1){
        out.shape="Hull";
        for(auto&w:worldParts[0])
            out.hullVerticesM.push_back(w-out.centerM);
        return out;
    }
    out.shape="Compound";
    for(auto&part:worldParts){
        std::vector<glm::dvec3> local;
        for(auto&w:part) local.push_back(w-out.centerM);
        out.subHullsM.push_back(local);
    }
    return out;
}
// --- Parametric composite objects ---------------------------
// A two-way ramp is a two-way ramp whatever season it is:
// the one generic composite object, replacing the old
// game-specific preset conversions. The object is ONE
// Compound collider; its parts are regenerated from type +
// parameters + half-size whenever either changes, so the
// editor shows parameters, not a pile of pieces. Split (in
// FieldBuilderState) turns it back into ordinary pieces.
std::vector<std::string> ParametricCompositeTypes(){
    return {"TwoWayRamp"};
}
std::string ParametricCompositeLabel(const std::string& type){
    if(type=="TwoWayRamp") return "Two-Way Ramp";
    return type;
}
std::vector<CompositeParamSpec> ParametricCompositeParams(
        const std::string& type,glm::dvec3 half){
    double hx=std::max(0.05,half.x), hy=std::max(0.05,half.y);
    double hz=std::max(0.05,half.z);
    if(type=="TwoWayRamp") return {
        {"ridgeOffsetM","Ridge offset X (m, 0=center)",0,-2,2},
        {"ridgeHeightM","Ridge height (m)",2*hz,0.02,10},
        {"flatTopM","Flat top width (m)",0,0,10}};
    (void)hx;
    return {};
}
bool IsParametricComposite(const Collider& c){
    if(c.compositeType.empty()) return false;
    for(auto&t:ParametricCompositeTypes())
        if(t==c.compositeType) return true;
    return false;
}
namespace {
// Parameter value with default + clamp from its spec.
double Param(const Collider& c,const std::string& key){
    for(auto&spec:ParametricCompositeParams(c.compositeType,
                                           c.halfExtentsM)){
        if(spec.key!=key) continue;
        auto it=c.compositeParams.find(key);
        double v=it==c.compositeParams.end()
            ?spec.defaultValue:it->second;
        if(!std::isfinite(v)) v=spec.defaultValue;
        return std::clamp(v,spec.minValue,spec.maxValue);
    }
    return 0;
}
// One local piece: center/half in the object frame, extra
// yaw about Z (the only rotation pieces ever need).
Collider LocalPiece(const Collider& base,const std::string& suffix,
                    const std::string& shape,glm::dvec3 center,
                    glm::dvec3 half,double extraYawDeg=0){
    Collider c;
    c.name=base.name+" "+suffix; c.shape=shape;
    c.material=base.material; c.centerM=center;
    c.halfExtentsM=half; c.yawDeg=extraYawDeg;
    return c;
}
// Hull vertices of a local piece, in the object frame.
std::vector<glm::dvec3> PieceHullVertices(const Collider& piece){
    glm::dvec3 h=glm::max(piece.halfExtentsM,
                          glm::dvec3{0.002,0.002,0.002});
    std::vector<glm::dvec3> local;
    if(piece.shape=="Wedge"||piece.shape=="Ramp"){
        // High edge at local +X (see ColliderContainsPoint).
        local={{-h.x,-h.y,-h.z},{h.x,-h.y,-h.z},
               {h.x,h.y,-h.z},{-h.x,h.y,-h.z},
               {h.x,-h.y,h.z},{h.x,h.y,h.z}};
    }else if(piece.shape=="Bar"){
        // Faceted prism along local Y; circumscribed so the
        // hull never undersizes the bar.
        double r=piece.radiusM>0?piece.radiusM:h.x;
        double hh=piece.halfHeightM>0?piece.halfHeightM:h.y;
        const int seg=12;
        double rr=r/std::cos(3.14159265358979/seg);
        for(int side=-1;side<=1;side+=2)
            for(int k=0;k<seg;++k){
                double a=2*3.14159265358979*k/seg;
                local.push_back({rr*std::cos(a),side*hh,
                                 rr*std::sin(a)});
            }
    }else{
        for(int k=0;k<8;++k)
            local.push_back({k&1?h.x:-h.x,k&2?h.y:-h.y,
                             k&4?h.z:-h.z});
    }
    glm::dmat3 rot=ColliderRotationDeg(piece.yawDeg,0,0);
    std::vector<glm::dvec3> out;
    for(auto&v:local) out.push_back(piece.centerM+rot*v);
    return out;
}
} // namespace
std::vector<Collider> BuildParametricPieces(const Collider& c){
    std::vector<Collider> pieces;
    double hx=std::max(0.05,c.halfExtentsM.x);
    double hy=std::max(0.05,c.halfExtentsM.y);
    double hz=std::max(0.05,c.halfExtentsM.z);
    const std::string& type=c.compositeType;
    if(type=="TwoWayRamp"){
        double ridgeH=std::clamp(Param(c,"ridgeHeightM"),
                                 0.02,2*hz);
        double flatHalf=std::clamp(Param(c,"flatTopM")/2,0.0,
                                   hx*0.9);
        double ridge=std::clamp(Param(c,"ridgeOffsetM"),
                                -hx+flatHalf+0.02,
                                hx-flatHalf-0.02);
        double zc=-hz+ridgeH/2;
        double leftSpan=(ridge-flatHalf)-(-hx);
        double rightSpan=hx-(ridge+flatHalf);
        pieces.push_back(LocalPiece(c,"ramp up","Wedge",
            {(-hx+ridge-flatHalf)/2,0,zc},
            {leftSpan/2,hy,ridgeH/2}));
        pieces.push_back(LocalPiece(c,"ramp down","Wedge",
            {(ridge+flatHalf+hx)/2,0,zc},
            {rightSpan/2,hy,ridgeH/2},180));
        if(flatHalf>0.001)
            pieces.push_back(LocalPiece(c,"flat top","Box",
                {ridge,0,zc},{flatHalf,hy,ridgeH/2}));
    }
    return pieces;
}
bool RegenerateParametricCollider(Collider& c,std::string& note){
    auto specs=ParametricCompositeParams(c.compositeType,
                                         c.halfExtentsM);
    if(specs.empty()){
        note="unknown composite type \""+c.compositeType+"\"";
        return false;
    }
    // Fill defaults + clamp, drop unknown keys: the stored
    // parameters are exactly the type's parameter set.
    std::map<std::string,double> params;
    for(auto&spec:specs){
        auto it=c.compositeParams.find(spec.key);
        double v=it==c.compositeParams.end()
            ?spec.defaultValue:it->second;
        if(!std::isfinite(v)) v=spec.defaultValue;
        params[spec.key]=std::clamp(v,spec.minValue,
                                    spec.maxValue);
    }
    c.compositeParams=params;
    c.halfExtentsM=glm::max(c.halfExtentsM,
                            glm::dvec3{0.05,0.05,0.05});
    auto pieces=BuildParametricPieces(c);
    if(pieces.empty()){
        note=ParametricCompositeLabel(c.compositeType)+
             " generated no parts";
        return false;
    }
    c.shape="Compound";
    c.hullVerticesM.clear();
    c.subHullsM.clear();
    for(auto&piece:pieces)
        c.subHullsM.push_back(PieceHullVertices(piece));
    note=ParametricCompositeLabel(c.compositeType)+": "+
         std::to_string(pieces.size())+
         " parts, one collider entry";
    return true;
}
bool SimplifyHullCollider(const Collider& in,
                          const HullSimplifyParams& params,
                          Collider& out,
                          HullSimplifyStats& stats,
                          std::string& note){
    out=in; stats=HullSimplifyStats{};
    // Simplifying rewrites the parts by hand, so the result is
    // no longer the parametric object it came from.
    out.compositeType.clear(); out.compositeParams.clear();
    auto parts=LocalHullParts(in);
    if(parts.empty()){
        note=in.name+" is a "+in.shape+
             ", not a Hull/Compound - nothing to simplify";
        return false;
    }
    auto tally=[&](const std::vector<std::vector<glm::dvec3>>& ps,
                   size_t& nParts,size_t& nVerts,
                   size_t& nFaces,double& vol){
        nParts=ps.size(); nVerts=0; nFaces=0; vol=0;
        for(auto&p:ps){
            nVerts+=p.size();
            auto f=ConvexHullFaces(p);
            nFaces+=f.size();
            vol+=f.empty()?0.0:HullVolumeM3(p,f);
        } };
    tally(parts,stats.partsBefore,stats.verticesBefore,
          stats.facesBefore,stats.volumeBeforeM3);
    double maxErrM=0;
    std::vector<std::vector<glm::dvec3>> simp;
    for(auto&p:parts){
        auto s=SimplifyPart(p,params,maxErrM);
        if(s.size()>=4&&PartVolume(s)>1e-12)
            simp.push_back(s);
    }
    if(simp.empty()){
        note="simplification collapsed "+in.name+
             " - lower the tolerance";
        return false;
    }
    // Merge touching parts when the merged hull adds no
    // more than tolerance-worth of volume. This condenses
    // Boolean sector pieces; the hole survives because
    // merging across it adds far more than tol*area.
    if(params.mergeParts){
        double tolM=std::max(0.0,params.toleranceMm)/1000.0;
        bool merged=true;
        while(merged&&simp.size()>1){
            merged=false;
            double bestGain=1e30; size_t bi=0,bj=0;
            std::vector<glm::dvec3> bestVerts;
            for(size_t i=0;i<simp.size();++i)
            for(size_t j=i+1;j<simp.size();++j){
                std::vector<glm::dvec3> all=simp[i];
                all.insert(all.end(),simp[j].begin(),
                           simp[j].end());
                auto cand=ExtremeOnly(DedupePoints(all,1e-9));
                if(cand.size()>128) continue;
                double gain=PartVolume(cand)-
                    PartVolume(simp[i])-PartVolume(simp[j]);
                // Surface-move error of the merge: how deep
                // original surface vertices end up inside
                // the merged hull (merging Boolean sectors
                // chords across the hole - that depth is
                // the hole shrinkage, and it must respect
                // the tolerance, not a volume allowance).
                auto candFaces=ConvexHullFaces(cand);
                double mergeErr=0;
                for(auto&v:all)
                    mergeErr=std::max(mergeErr,
                        -HullSignedDistanceM(candFaces,v));
                double allowance=tolM*std::min(
                    PartArea(simp[i]),PartArea(simp[j]))+1e-12;
                if(mergeErr<=tolM+1e-12&&
                   gain<=allowance&&gain<bestGain){
                    bestGain=gain; bi=i; bj=j;
                    bestVerts=cand;
                    maxErrM=std::max(maxErrM,mergeErr);
                }
            }
            if(bestGain<1e29){
                auto s=SimplifyPart(bestVerts,params,maxErrM);
                if(s.size()>=4){
                    simp[bi]=s;
                    simp.erase(simp.begin()+bj);
                    merged=true;
                }
            }
        }
    }
    tally(simp,stats.partsAfter,stats.verticesAfter,
          stats.facesAfter,stats.volumeAfterM3);
    stats.maxErrorMm=maxErrM*1000.0;
    out=in;
    out.hullVerticesM.clear(); out.subHullsM.clear();
    if(simp.size()==1){
        out.shape="Hull";
        out.hullVerticesM=simp[0];
    }else{
        out.shape="Compound";
        out.subHullsM=simp;
    }
    // Refresh the local bounding box from the result.
    glm::dvec3 mn{1e30,1e30,1e30},mx{-1e30,-1e30,-1e30};
    for(auto&p:simp) for(auto&v:p){
        mn=glm::min(mn,v); mx=glm::max(mx,v); }
    out.halfExtentsM=glm::max(
        glm::max(glm::abs(mn),glm::abs(mx)),
        glm::dvec3{0.005,0.005,0.005});
    char buf[256];
    std::snprintf(buf,sizeof(buf),
        "%s: %zu part%s/%zu verts -> %zu part%s/%zu verts, "
        "volume %.4f -> %.4f m3, max surface move %.1f mm",
        in.name.c_str(),stats.partsBefore,
        stats.partsBefore==1?"":"s",stats.verticesBefore,
        stats.partsAfter,stats.partsAfter==1?"":"s",
        stats.verticesAfter,stats.volumeBeforeM3,
        stats.volumeAfterM3,stats.maxErrorMm);
    note=buf;
    return true;
}
// --- Boolean subtract (base minus cutter) ---------------------
// Convex polyhedron as polygon faces (world NWU). Clipping by
// half-planes is all the Boolean needs: the cutter is convex,
// so base-minus-cutter partitions into convex pieces, one per
// cutter face (outside that face, inside all previous ones).
namespace {
struct Poly { std::vector<std::vector<glm::dvec3>> faces; };
double ColliderRadiusM(const Collider& c){
    if(c.radiusM>0) return c.radiusM;
    if(c.shape=="Bar") return std::max(0.005,c.halfExtentsM.x);
    if(c.shape=="Sphere")
        return std::max({0.005,c.halfExtentsM.x,c.halfExtentsM.y,
                         c.halfExtentsM.z});
    return std::max(0.005,std::max(c.halfExtentsM.x,
                                   c.halfExtentsM.y));
}
double ColliderHalfHeightM(const Collider& c,double radiusM){
    if(c.halfHeightM>0) return c.halfHeightM;
    if(c.shape=="Bar") return std::max(0.005,c.halfExtentsM.y);
    if(c.shape=="Capsule")
        return std::max(0.01,c.halfExtentsM.z-radiusM);
    return std::max(0.005,c.halfExtentsM.z);
}
// Local (pre-rotation) surface vertices approximating the
// collider solid; exact for Box/Wedge/Hull.
std::vector<glm::dvec3> ColliderLocalVertices(const Collider& c,
                                              int segments){
    glm::dvec3 h=glm::max(c.halfExtentsM,
                          glm::dvec3{0.005,0.005,0.005});
    std::vector<glm::dvec3> v;
    const double pi=3.14159265358979;
    if(c.shape=="Hull"&&c.hullVerticesM.size()>=4)
        return c.hullVerticesM;
    if(c.shape=="Compound"){
        for(auto&part:c.subHullsM)
            v.insert(v.end(),part.begin(),part.end());
        if(!v.empty()) return v;
    }
    if(c.shape=="Wedge"||c.shape=="Ramp"){
        // Triangular prism, high edge at local +X.
        return {{-h.x,-h.y,-h.z},{h.x,-h.y,-h.z},{h.x,h.y,-h.z},
                {-h.x,h.y,-h.z},{h.x,-h.y,h.z},{h.x,h.y,h.z}};
    }
    if(c.shape=="Cylinder"||c.shape=="Capsule"||
       c.shape=="Bar"||c.shape=="Sphere"){
        double r=ColliderRadiusM(c);
        double hh=ColliderHalfHeightM(c,r);
        int n=std::max(6,segments);
        auto ring=[&](glm::dvec3 center,glm::dvec3 axisU,
                      glm::dvec3 axisV,double radius){
            for(int i=0;i<n;++i){
                double a=2*pi*i/n;
                v.push_back(center+axisU*(radius*std::cos(a))+
                            axisV*(radius*std::sin(a)));
            } };
        if(c.shape=="Bar"){ // axis local Y, rings in XZ
            ring({0,-hh,0},{1,0,0},{0,0,1},r);
            ring({0, hh,0},{1,0,0},{0,0,1},r);
        }else if(c.shape=="Cylinder"){
            ring({0,0,-hh},{1,0,0},{0,1,0},r);
            ring({0,0, hh},{1,0,0},{0,1,0},r);
        }else if(c.shape=="Capsule"){
            ring({0,0,-hh},{1,0,0},{0,1,0},r);
            ring({0,0, hh},{1,0,0},{0,1,0},r);
            for(double sgn:{-1.0,1.0}){
                for(double deg:{30.0,60.0}){
                    double a=deg*pi/180.0;
                    ring({0,0,sgn*(hh+r*std::sin(a))},
                         {1,0,0},{0,1,0},r*std::cos(a));
                }
                v.push_back({0,0,sgn*(hh+r)});
            }
        }else{ // Sphere: latitude rings + poles
            int rings=std::max(3,segments/6);
            for(int k=1;k<rings;++k){
                double a=pi*k/rings; // from +Z pole
                ring({0,0,r*std::cos(a)},{1,0,0},{0,1,0},
                     r*std::sin(a));
            }
            v.push_back({0,0,r}); v.push_back({0,0,-r});
        }
        return v;
    }
    for(int k=0;k<8;++k) // Box (default)
        v.push_back({k&1?h.x:-h.x,k&2?h.y:-h.y,k&4?h.z:-h.z});
    return v;
}
std::vector<glm::dvec3> ColliderWorldVertices(const Collider& c,
                                              int segments){
    glm::dmat3 rot=ColliderRotationDeg(c);
    auto v=ColliderLocalVertices(c,segments);
    for(auto&p:v) p=c.centerM+rot*p;
    return v;
}
Poly PolyFromVertices(const std::vector<glm::dvec3>& verts){
    Poly poly;
    auto faces=ConvexHullFaces(verts);
    for(auto&f:faces)
        poly.faces.push_back({verts[f.v[0]],verts[f.v[1]],
                              verts[f.v[2]]});
    return poly;
}
std::vector<glm::dvec3> PolyVertices(const Poly& poly){
    std::vector<glm::dvec3> all;
    for(auto&f:poly.faces) for(auto&p:f) all.push_back(p);
    return DedupePoints(all,1e-9);
}
double PolyVolume(const Poly& poly){
    // Divergence theorem over the Poly's own faces, NOT a
    // fresh ConvexHullFaces(PolyVertices): clipped pieces
    // carry many exactly-coplanar/collinear vertices (cap
    // crossings on cutter tangent planes, generated-hull
    // cover faces), and re-triangulating that vertex set
    // double-counted surface - overlap for Asher's hub hull
    // read 0.55 m3 against a 0.0026 m3 base, piece volumes
    // summed past the base, and BooleanCutColliders then
    // reported "cutter does not overlap the base" while the
    // overlap list showed a huge shared volume. The Poly
    // faces are consistently outward-oriented (hull faces
    // outward; ClipPoly keeps face order and winds its cap
    // around +n, the kept side's outward normal), so the
    // signed fan sum is the exact volume and overlap/cut
    // accounting agree by construction.
    double vol=0;
    for(auto&face:poly.faces)
        for(size_t i=1;i+1<face.size();++i)
            vol+=glm::dot(face[0],
                          glm::cross(face[i],face[i+1]));
    return std::abs(vol)/6.0;
}
// Keep the n.x <= d side. Adds the cap polygon where the
// plane cuts, ordered around its centroid so later clips
// see a proper loop.
Poly ClipPoly(const Poly& in,glm::dvec3 n,double d){
    const double eps=1e-10;
    Poly out;
    std::vector<glm::dvec3> cap;
    for(auto&face:in.faces){
        std::vector<glm::dvec3> kept;
        size_t m=face.size();
        for(size_t i=0;i<m;++i){
            glm::dvec3 a=face[i], b=face[(i+1)%m];
            double da=glm::dot(n,a)-d, db=glm::dot(n,b)-d;
            if(da<=eps) kept.push_back(a);
            if((da<0&&db>0)||(da>0&&db<0)){
                double t=da/(da-db);
                glm::dvec3 hit=a+(b-a)*t;
                kept.push_back(hit);
                cap.push_back(hit);
            }
        }
        if(kept.size()>=3) out.faces.push_back(kept);
    }
    cap=DedupePoints(cap,1e-9);
    if(cap.size()>=3){
        glm::dvec3 centroid{0,0,0};
        for(auto&p:cap) centroid+=p;
        centroid/=double(cap.size());
        glm::dvec3 seed=std::abs(n.z)<0.9?glm::dvec3{0,0,1}
                                         :glm::dvec3{1,0,0};
        glm::dvec3 u=glm::normalize(glm::cross(n,seed));
        glm::dvec3 w=glm::cross(n,u);
        std::sort(cap.begin(),cap.end(),
            [&](const glm::dvec3&a,const glm::dvec3&b){
                return std::atan2(glm::dot(a-centroid,w),
                                  glm::dot(a-centroid,u))<
                       std::atan2(glm::dot(b-centroid,w),
                                  glm::dot(b-centroid,u)); });
        out.faces.push_back(cap);
    }
    return out;
}
struct Plane { glm::dvec3 n; double d; }; // inside: n.x <= d
// Cutter as outward face planes. Cylinder/Bar facets are
// tangent planes (circumscribed prism: hole never smaller
// than the cylinder); Sphere hull is scaled so its closest
// facet sits at the radius (hole contains the sphere).
std::vector<Plane> CutterPlanes(const Collider& cutter,
                                int segments){
    std::vector<Plane> planes;
    glm::dmat3 rot=ColliderRotationDeg(cutter);
    if(cutter.shape=="Cylinder"||cutter.shape=="Bar"){
        double r=ColliderRadiusM(cutter);
        double hh=ColliderHalfHeightM(cutter,r);
        glm::dvec3 axis=rot*(cutter.shape=="Bar"
            ?glm::dvec3{0,1,0}:glm::dvec3{0,0,1});
        glm::dvec3 u=rot*(cutter.shape=="Bar"
            ?glm::dvec3{1,0,0}:glm::dvec3{1,0,0});
        glm::dvec3 w=glm::cross(axis,u);
        const double pi=3.14159265358979;
        for(int i=0;i<segments;++i){
            double a=2*pi*i/segments;
            glm::dvec3 n=u*std::cos(a)+w*std::sin(a);
            planes.push_back({n,glm::dot(n,cutter.centerM)+r});
        }
        planes.push_back({axis,glm::dot(axis,cutter.centerM)+hh});
        planes.push_back({-axis,glm::dot(-axis,cutter.centerM)+hh});
        return planes;
    }
    auto verts=ColliderWorldVertices(cutter,segments);
    auto faces=ConvexHullFaces(verts);
    if(cutter.shape=="Sphere"&&!faces.empty()){
        double r=ColliderRadiusM(cutter), minDist=1e30;
        for(auto&f:faces)
            minDist=std::min(minDist,
                f.d-glm::dot(f.normal,cutter.centerM));
        if(minDist>1e-9&&minDist<r){
            double scale=r/minDist;
            for(auto&p:verts)
                p=cutter.centerM+(p-cutter.centerM)*scale;
            faces=ConvexHullFaces(verts);
        }
    }
    for(auto&f:faces) planes.push_back({f.normal,f.d});
    return planes;
}
} // namespace
bool ColliderContainsPoint(const Collider& c,glm::dvec3 worldNwu,
                           double epsM){
    glm::dmat3 rot=ColliderRotationDeg(c);
    // R is orthonormal: inverse = transpose (glm column-major,
    // rot[i] is column i, so local component i = dot(col i, d)).
    glm::dvec3 d=worldNwu-c.centerM;
    glm::dvec3 p{glm::dot(rot[0],d),glm::dot(rot[1],d),
                 glm::dot(rot[2],d)};
    glm::dvec3 h=c.halfExtentsM;
    if(c.shape=="Wedge"||c.shape=="Ramp"){
        if(h.x<=0) return false;
        return std::abs(p.y)<=h.y+epsM&&p.x<=h.x+epsM&&
               p.x>=-h.x-epsM&&p.z>=-h.z-epsM&&
               p.z<=h.z*p.x/h.x+epsM;
    }
    if(c.shape=="Cylinder"){
        double r=ColliderRadiusM(c);
        return std::hypot(p.x,p.y)<=r+epsM&&
               std::abs(p.z)<=ColliderHalfHeightM(c,r)+epsM;
    }
    if(c.shape=="Bar"){
        double r=ColliderRadiusM(c);
        return std::hypot(p.x,p.z)<=r+epsM&&
               std::abs(p.y)<=ColliderHalfHeightM(c,r)+epsM;
    }
    if(c.shape=="Capsule"){
        double r=ColliderRadiusM(c);
        double hh=ColliderHalfHeightM(c,r);
        double cz=std::clamp(p.z,-hh,hh);
        return glm::length(p-glm::dvec3{0,0,cz})<=r+epsM;
    }
    if(c.shape=="Sphere")
        return glm::length(p)<=ColliderRadiusM(c)+epsM;
    if(c.shape=="Hull"&&c.hullVerticesM.size()>=4){
        auto faces=ConvexHullFaces(c.hullVerticesM);
        return !faces.empty()&&HullContains(faces,p,epsM);
    }
    if(c.shape=="Compound"){
        for(auto&part:c.subHullsM){
            auto faces=ConvexHullFaces(part);
            if(!faces.empty()&&HullContains(faces,p,epsM))
                return true;
        }
        return false;
    }
    return std::abs(p.x)<=h.x+epsM&&std::abs(p.y)<=h.y+epsM&&
           std::abs(p.z)<=h.z+epsM;
}
double BooleanOverlapVolumeM3(const Collider& base,
                              const Collider& cutter,
                              int segments){
    // Compound: sum over parts (parts are disjoint or
    // touching, so the sum is the shared volume).
    if(base.shape=="Compound"||cutter.shape=="Compound"){
        auto partCollider=[](const Collider& c,
                const std::vector<glm::dvec3>& part){
            Collider t=c; t.shape="Hull";
            t.compositeType.clear(); t.compositeParams.clear();
            t.hullVerticesM=part; t.subHullsM.clear();
            return t; };
        double total=0;
        if(base.shape=="Compound"&&cutter.shape=="Compound"){
            for(auto&bp:base.subHullsM)
                for(auto&cp:cutter.subHullsM)
                    total+=BooleanOverlapVolumeM3(
                        partCollider(base,bp),
                        partCollider(cutter,cp),segments);
        }else if(base.shape=="Compound"){
            for(auto&bp:base.subHullsM)
                total+=BooleanOverlapVolumeM3(
                    partCollider(base,bp),cutter,segments);
        }else{
            for(auto&cp:cutter.subHullsM)
                total+=BooleanOverlapVolumeM3(
                    base,partCollider(cutter,cp),segments);
        }
        return std::min(total,ColliderVolumeM3(base));
    }
    segments=std::clamp(segments,6,64);
    if(cutter.shape=="Sphere"||cutter.shape=="Capsule")
        segments=std::min(segments,16);
    // Cheap reject: bounding spheres (center + farthest
    // half-extent corner) before any clipping. Hull pieces
    // in a big field mostly fail here.
    auto boundR=[](const Collider& c){
        double r=glm::length(c.halfExtentsM);
        if(c.shape=="Cylinder"||c.shape=="Bar"||
           c.shape=="Capsule"||c.shape=="Sphere")
            r=std::max(r,std::hypot(ColliderRadiusM(c),
                ColliderHalfHeightM(c,ColliderRadiusM(c))));
        for(auto&v:c.hullVerticesM)
            r=std::max(r,glm::length(v));
        for(auto&part:c.subHullsM)
            for(auto&v:part)
                r=std::max(r,glm::length(v));
        return r; };
    if(glm::length(base.centerM-cutter.centerM)>
       boundR(base)+boundR(cutter))
        return 0;
    Poly inter=PolyFromVertices(
        ColliderWorldVertices(base,segments));
    if(inter.faces.empty()) return 0;
    for(auto&pl:CutterPlanes(cutter,segments)){
        inter=ClipPoly(inter,pl.n,pl.d);
        if(inter.faces.empty()) return 0;
    }
    double vol=PolyVolume(inter);
    return vol>1e-10?vol:0;
}
bool BooleanCutColliders(const Collider& base,
                         const Collider& cutter,int segments,
                         std::vector<Collider>& out,
                         std::string& note){
    out.clear();
    // Compound base: cut each part, collect all pieces.
    // Compound cutter: subtract its parts one at a time
    // (a convex-hull cutter would fill the compound's
    // hole/notch, which is exactly what must not happen).
    if(base.shape=="Compound"||cutter.shape=="Compound"){
        auto partCollider=[](const Collider& c,
                const std::vector<glm::dvec3>& part){
            Collider t=c; t.shape="Hull";
            t.compositeType.clear(); t.compositeParams.clear();
            t.hullVerticesM=part; t.subHullsM.clear();
            return t; };
        if(cutter.shape=="Compound"){
            std::vector<Collider> cur{base};
            for(auto&cp:cutter.subHullsM){
                std::vector<Collider> next;
                for(auto&piece:cur){
                    std::vector<Collider> cut;
                    std::string n2;
                    if(BooleanCutColliders(piece,
                            partCollider(cutter,cp),
                            segments,cut,n2))
                        next.insert(next.end(),cut.begin(),
                                    cut.end());
                    else if(BooleanOverlapVolumeM3(piece,
                            partCollider(cutter,cp),
                            segments)<=1e-10)
                        next.push_back(piece);
                    // else: covered by this part, consumed
                }
                cur=next;
                if(cur.empty()) break;
            }
            if(cur.empty()){
                note="cutter covers the whole base - "
                     "nothing left";
                return false;
            }
            if(cur.size()==1&&cur[0].name==base.name&&
               cur[0].shape==base.shape){
                note="cutter does not overlap the base";
                return false;
            }
            out=cur;
            note="boolean cut: compound cutter, "+
                 std::to_string(out.size())+" hull pieces";
            return true;
        }
        bool anyOverlap=false;
        for(auto&bp:base.subHullsM){
            std::vector<Collider> cut; std::string n2;
            Collider part=partCollider(base,bp);
            if(BooleanCutColliders(part,cutter,segments,
                                   cut,n2)){
                anyOverlap=true;
                out.insert(out.end(),cut.begin(),cut.end());
            }else if(BooleanOverlapVolumeM3(part,cutter,
                                            segments)>1e-10){
                anyOverlap=true; // part consumed whole
            }else{
                out.push_back(part); // untouched part stays
            }
        }
        if(!anyOverlap){
            out.clear();
            note="cutter does not overlap the base";
            return false;
        }
        if(out.empty()){
            note="cutter covers the whole base - "
                 "nothing left";
            return false;
        }
        note="boolean cut: compound base, "+
             std::to_string(out.size())+" hull pieces";
        return true;
    }
    segments=std::clamp(segments,6,64);
    // Sphere/Capsule cutters facet in two directions, so the
    // same segment count would explode the piece count.
    if(cutter.shape=="Sphere"||cutter.shape=="Capsule")
        segments=std::min(segments,16);
    Poly basePoly=PolyFromVertices(
        ColliderWorldVertices(base,segments));
    double baseVol=PolyVolume(basePoly);
    if(basePoly.faces.empty()||baseVol<=1e-12){
        note="base collider has no volume to cut";
        return false;
    }
    auto planes=CutterPlanes(cutter,segments);
    if(planes.empty()){
        note="cutter collider has no volume";
        return false;
    }
    // Overlap volume by the exact clipping BooleanOverlap-
    // VolumeM3 (the overlap list) uses, so Apply can never
    // disagree with the list: if the list shows shared
    // volume, the cut proceeds; the status only says
    // "does not overlap" when this is truly ~0.
    Poly inter=basePoly;
    for(auto&pl:planes){
        inter=ClipPoly(inter,pl.n,pl.d);
        if(inter.faces.empty()) break;
    }
    double overlapVol=PolyVolume(inter);
    if(overlapVol<=1e-10){
        note="cutter does not overlap the base";
        return false;
    }
    std::vector<Poly> pieces;
    double keptVol=0;
    for(size_t i=0;i<planes.size();++i){
        Poly piece=ClipPoly(basePoly,-planes[i].n,-planes[i].d);
        for(size_t j=0;j<i&&!piece.faces.empty();++j)
            piece=ClipPoly(piece,planes[j].n,planes[j].d);
        double vol=PolyVolume(piece);
        if(vol>1e-10){ pieces.push_back(piece); keptVol+=vol; }
    }
    if(pieces.empty()||keptVol<=1e-10){
        note="cutter covers the whole base - nothing left";
        return false;
    }
    std::string group=base.name+" (boolean cut)";
    int k=0;
    for(auto&piece:pieces){
        auto verts=PolyVertices(piece);
        // Drop interior points the clipping left behind -
        // but only when the hull triangulation of this
        // coplanar-heavy vertex set reproduces the piece
        // volume; otherwise keep every vertex (Jolt's hull
        // handles interior points) rather than dropping a
        // real piece or shrinking it.
        std::vector<glm::dvec3> kept=verts;
        auto faces=ConvexHullFaces(verts);
        if(!faces.empty()){
            std::vector<char> used(verts.size(),0);
            for(auto&f:faces) for(int t=0;t<3;++t) used[f.v[t]]=1;
            std::vector<glm::dvec3> filtered;
            for(size_t i=0;i<verts.size();++i)
                if(used[i]) filtered.push_back(verts[i]);
            double pieceVol=PolyVolume(piece);
            if(filtered.size()>=4&&
               std::abs(HullVolumeM3(verts,faces)-pieceVol)<=
                   0.01*pieceVol+1e-12)
                kept=filtered;
        }
        if(kept.size()>128)
            kept=SimplifyHullPoints(kept,128,0.001);
        if(kept.size()<4) continue;
        glm::dvec3 mn=kept[0],mx=kept[0];
        for(auto&p:kept){ mn=glm::min(mn,p); mx=glm::max(mx,p); }
        Collider c;
        c.name=base.name+" cut "+std::to_string(++k);
        c.shape="Hull"; c.material=base.material; c.group=group;
        c.centerM=(mn+mx)*0.5;
        c.halfExtentsM=glm::max((mx-mn)*0.5,
                                glm::dvec3{0.005,0.005,0.005});
        for(auto&p:kept) c.hullVerticesM.push_back(p-c.centerM);
        out.push_back(c);
    }
    if(out.empty()){
        note="cut produced no solid pieces";
        return false;
    }
    char buf[200];
    std::snprintf(buf,sizeof(buf),
        "boolean cut: %zu hull piece%s, %d segments, "
        "removed %.1f%% of base volume",
        out.size(),out.size()==1?"":"s",segments,
        100.0*std::clamp(overlapVol/baseVol,0.0,1.0));
    note=buf;
    return true;
}
std::vector<glm::dvec3> ExpandSpawnGrid(const SpawnGrid& g){
    std::vector<glm::dvec3> out;
    int nx=std::max(0,g.countX), ny=std::max(0,g.countY);
    double yaw=g.yawDeg*3.14159265358979/180.0;
    double cs=std::cos(yaw), sn=std::sin(yaw);
    for(int iy=0;iy<ny;++iy) for(int ix=0;ix<nx;++ix){
        double lx=ix*g.spacingXM, ly=iy*g.spacingYM;
        if(g.anchor=="Center"){
            lx-=(nx-1)*g.spacingXM/2; ly-=(ny-1)*g.spacingYM/2;
        }
        out.push_back({g.positionM.x+lx*cs-ly*sn,
                       g.positionM.y+lx*sn+ly*cs, g.positionM.z});
    }
    return out;
}
std::vector<std::string> ValidateFieldManifestAll(const FieldManifest& m) {
    std::vector<std::string> errs;
    if (m.schemaVersion!="1.0.0") errs.push_back("unsupported schemaVersion "+m.schemaVersion);
    if (m.fieldLengthM<=0||m.fieldWidthM<=0) errs.push_back("field dimensions must be positive");
    if (m.coordinateFrame!="WPILibBlueOriginNWU") errs.push_back("coordinateFrame must be WPILibBlueOriginNWU");
    auto inBounds=[&](glm::dvec3 p){ return p.x>=-1&&p.x<=m.fieldLengthM+1&&p.y>=-1&&p.y<=m.fieldWidthM+1&&p.z>=-1; };
    for (size_t i=0;i<m.scoringZones.size();++i) { auto& z=m.scoringZones[i];
        std::string who=z.id.empty()?"scoring zone #"+std::to_string(i):"zone "+z.id;
        if (z.id.empty()) errs.push_back(who+" missing id");
        for (size_t j=i+1;j<m.scoringZones.size();++j)
            if (!z.id.empty()&&m.scoringZones[j].id==z.id)
                errs.push_back("duplicate zone id "+z.id);
        if (z.type!="PieceEntersZone"&&z.type!="RobotInZone") errs.push_back(who+" bad type");
        if (z.shape!="Box"&&z.shape!="Cylinder"&&z.shape!="Wedge"&&z.shape!="Ramp"&&z.shape!="Sphere") errs.push_back(who+" bad shape");
        if (z.halfExtentsM.x<0||z.halfExtentsM.y<0||z.halfExtentsM.z<0||z.radiusM<0||z.halfHeightM<0)
            errs.push_back(who+" negative size");
        if (z.onScorePieceAction!="Keep"&&z.onScorePieceAction!="Despawn"&&z.onScorePieceAction!="TeleportToExit")
            errs.push_back(who+" bad onScorePieceAction");
    }
    for (auto& o: m.indicatorLights) {
        std::string who="indicator light "+(o.name.empty()?std::string("(unnamed)"):o.name);
        if (o.alliance!="Blue"&&o.alliance!="Red") errs.push_back(who+" bad alliance");
        if (o.halfExtentsM.x<0||o.halfExtentsM.y<0||o.halfExtentsM.z<0)
            errs.push_back(who+" negative half extents");
        if (o.flashLastS<0||o.flashHz<0) errs.push_back(who+" negative flash setting");
        bool zoneFound=false;
        for (auto& z: m.scoringZones) if (z.id==o.zoneId) zoneFound=true;
        if (!o.zoneId.empty()&&!zoneFound)
            errs.push_back(who+" bound to unknown zone "+o.zoneId);
        for (auto& sn: o.segmentNames) {
            bool segFound=false;
            for (auto& s: m.matchTiming.segments)
                if (s.name==sn) segFound=true;
            if (!segFound)
                errs.push_back(who+" unknown timeframe "+sn);
        }
        if (!o.faceTrianglesM.empty()&&
            o.faceTrianglesM.size()%3!=0)
            errs.push_back(who+" face triangles not in triples");
    }
    for (auto& c: m.colliders) {
        if (c.shape!="Box"&&c.shape!="Cylinder"&&c.shape!="Capsule"&&c.shape!="Ramp"&&c.shape!="Wedge"&&c.shape!="Bar"&&c.shape!="Hull"&&c.shape!="Sphere"&&c.shape!="Compound")
            errs.push_back("collider "+c.name+" bad shape");
        if (c.halfExtentsM.x<0||c.halfExtentsM.y<0||c.halfExtentsM.z<0)
            errs.push_back("collider "+c.name+" negative half extents");
        if (!c.compositeType.empty()) {
            auto specs=ParametricCompositeParams(c.compositeType,
                                                 c.halfExtentsM);
            if (specs.empty())
                errs.push_back("collider "+c.name+
                    " bad compositeType "+c.compositeType);
            if (c.shape!="Compound")
                errs.push_back("collider "+c.name+
                    " parametric composite must be Compound");
            for (auto&[key,value]:c.compositeParams) {
                bool known=false;
                for (auto&spec:specs) known=known||spec.key==key;
                if (!known)
                    errs.push_back("collider "+c.name+
                        " unknown composite param "+key);
                if (!std::isfinite(value))
                    errs.push_back("collider "+c.name+
                        " composite param "+key+" not finite");
            }
        }
        if (c.oneWayAppliesTo!="Pieces"&&c.oneWayAppliesTo!="All")
            errs.push_back("collider "+c.name+" bad oneWayAppliesTo");
        if (!std::isfinite(c.oneWayYawDeg+c.oneWayPitchDeg))
            errs.push_back("collider "+c.name+" one-way direction not finite");
        if (c.shape=="Compound") {
            if (c.subHullsM.empty())
                errs.push_back("collider "+c.name+" Compound needs at least 1 sub-hull");
            if (c.subHullsM.size()>256)
                errs.push_back("collider "+c.name+" Compound has too many sub-hulls (max 256)");
            for (size_t pi=0;pi<c.subHullsM.size();++pi) {
                auto& part=c.subHullsM[pi];
                std::string who="collider "+c.name+" sub-hull #"+std::to_string(pi);
                if (part.size()<4) { errs.push_back(who+" needs at least 4 vertices"); continue; }
                if (part.size()>128) { errs.push_back(who+" has too many vertices (max 128)"); continue; }
                bool finite=true;
                for (auto&v:part) finite=finite&&std::isfinite(v.x+v.y+v.z);
                auto faces=finite?ConvexHullFaces(part):std::vector<HullFace>{};
                if (!finite) errs.push_back(who+" vertex not finite");
                else if (faces.empty()||HullVolumeM3(part,faces)<1e-12)
                    errs.push_back(who+" vertices are flat/degenerate");
            }
        }
        if (c.shape=="Hull") {
            if (c.hullVerticesM.size()<4)
                errs.push_back("collider "+c.name+" Hull needs at least 4 vertices");
            else if (c.hullVerticesM.size()>128)
                errs.push_back("collider "+c.name+" Hull has too many vertices (max 128)");
            else {
                bool finite=true;
                for (auto&v:c.hullVerticesM)
                    finite=finite&&std::isfinite(v.x+v.y+v.z);
                auto faces=finite?ConvexHullFaces(c.hullVerticesM)
                                 :std::vector<HullFace>{};
                if (!finite)
                    errs.push_back("collider "+c.name+" Hull vertex not finite");
                else if (faces.empty()||
                         HullVolumeM3(c.hullVerticesM,faces)<1e-9)
                    errs.push_back("collider "+c.name+" Hull vertices are flat/degenerate");
            }
        }
    }
    for (size_t i=0;i<m.pieceTypes.size();++i) { auto& t=m.pieceTypes[i];
        std::string who=t.id.empty()?"piece type #"+std::to_string(i):"piece "+t.id;
        if (t.id.empty()) errs.push_back(who+" missing id");
        for (size_t j=i+1;j<m.pieceTypes.size();++j)
            if (!t.id.empty()&&m.pieceTypes[j].id==t.id)
                errs.push_back("duplicate piece type id "+t.id);
        if (t.shape!="Sphere"&&t.shape!="Box"&&t.shape!="Cylinder"&&t.shape!="Capsule")
            errs.push_back(who+" bad shape");
        if (t.diameterM<=0||t.massKg<=0) errs.push_back(who+" diameter/mass must be positive");
        if (t.sizeM.x<0||t.sizeM.y<0||t.sizeM.z<0) errs.push_back(who+" sizeM must not be negative (0 = use diameter)");
        if (t.friction<0||t.restitution<0||t.restitution>1) errs.push_back(who+" friction/restitution out of range");
        if (t.count<0) errs.push_back(who+" count negative");
        if (t.sizeToleranceM<0) errs.push_back(who+" size tolerance negative");
        for (auto& sub:t.subShapes)
            if (sub.shape!="Box"&&sub.shape!="Sphere"&&sub.shape!="Cylinder"&&
                sub.shape!="Cone"&&sub.shape!="Frustum"&&sub.shape!="Wedge")
                errs.push_back(who+" bad sub-shape "+sub.shape);
        if (t.SizeMinM()>t.diameterM||t.diameterM>t.SizeMaxM()||
            t.SizeMinM()>t.SizeMaxM())
            errs.push_back(who+" size min<=nominal<=max violated");
    }
    for (auto& [k,v]: m.allianceStations) {
        if (v.camFovDeg<10||v.camFovDeg>170) errs.push_back("station "+k+" camera FOV out of range");
        if (v.camPitchDeg<-90||v.camPitchDeg>90) errs.push_back("station "+k+" camera pitch out of range");
    }
    for (size_t i=0;i<m.pieceSpawns.size();++i) { auto& s=m.pieceSpawns[i];
        bool known=false; for (auto& t:m.pieceTypes) known |= t.id==s.typeId;
        if (!known) errs.push_back("spawn #"+std::to_string(i)+" unknown piece type "+s.typeId);
    }
    for (auto& g:m.spawnGrids) {
        bool known=false; for (auto& t:m.pieceTypes) known |= t.id==g.typeId;
        if (!known) errs.push_back("grid "+g.name+" unknown piece type "+g.typeId);
        if (g.countX<1||g.countY<1) errs.push_back("grid "+g.name+" count must be >= 1");
        if (g.spacingXM<=0||g.spacingYM<=0) errs.push_back("grid "+g.name+" spacing must be positive");
        if (g.anchor!="Center"&&g.anchor!="Corner")
            errs.push_back("grid "+g.name+" anchor must be Center or Corner");
    }
    for (auto& s:m.pieceSpawners) {
        std::string who="piece spawner "+
            (s.name.empty()?std::string("(unnamed)"):s.name);
        bool known=false;
        for (auto& t:m.pieceTypes) known |= t.id==s.typeId;
        if (!known) errs.push_back(who+" unknown piece type "+s.typeId);
        if (!std::isfinite(s.positionM.x+s.positionM.y+
                s.positionM.z+s.yawDeg))
            errs.push_back(who+" position/yaw not finite");
        if (s.capacity<0)
            errs.push_back(who+" capacity negative (0 = unlimited)");
        if (s.startingStock<0)
            errs.push_back(who+" starting stock negative");
        if (s.capacity>0&&s.startingStock>s.capacity)
            errs.push_back(who+" starting stock over capacity");
        if (s.spawnAreaSizeM.x<=0||s.spawnAreaSizeM.y<=0||
            s.spawnAreaSizeM.z<=0)
            errs.push_back(who+" spawn area size must be positive");
        if (!s.spawnEvent.empty()&&s.spawnEvent==s.addEvent)
            errs.push_back(who+" spawn and add events must differ");
    }
    for (auto& z:m.startZones) {
        std::string who="start zone "+
            (z.name.empty()?std::string("(unnamed)"):z.name);
        if (z.alliance!="Blue"&&z.alliance!="Red")
            errs.push_back(who+" alliance must be Blue or Red");
        if (z.sizeM.x<=0||z.sizeM.y<=0)
            errs.push_back(who+" size must be positive");
        if (!z.mustTouchEdge.empty()&&
            z.mustTouchEdge!="MinX"&&z.mustTouchEdge!="MaxX"&&
            z.mustTouchEdge!="MinY"&&z.mustTouchEdge!="MaxY")
            errs.push_back(who+" mustTouchEdge invalid");
        if (z.touchToleranceM<0)
            errs.push_back(who+" touch tolerance negative");
    }
    // Segments may overlap / leave gaps (overlays stack).
    for (auto& seg: m.matchTiming.segments) {
        if (seg.endS<=seg.startS) errs.push_back("segment "+seg.name+" end<=start");
        if (seg.activeAlliance!="Both"&&seg.activeAlliance!="Blue"&&
            seg.activeAlliance!="Red"&&seg.activeAlliance!="AutoWinner"&&
            seg.activeAlliance!="AutoLoser"&&seg.activeAlliance!="None")
            errs.push_back("segment "+seg.name+" activeAlliance invalid");
        if (seg.pointsMultiplier<0)
            errs.push_back("segment "+seg.name+" pointsMultiplier negative");
    }
    return errs;
}
std::vector<std::string> CheckStartZones(
        const FieldManifest& m,
        const std::vector<RobotStartPose>& robots){
    std::vector<std::string> out;
    const double k=3.141592653589793/180.0;
    auto corners=[&](const RobotStartPose& r){
        std::vector<glm::dvec2> cs;
        double c=std::cos(r.headingDeg*k),
               sn=std::sin(r.headingDeg*k);
        for(double sx:{-1.0,1.0}) for(double sy:{-1.0,1.0}){
            glm::dvec2 local{sx*r.lengthM/2,sy*r.widthM/2};
            cs.push_back(r.centerM+glm::dvec2{
                c*local.x-sn*local.y,sn*local.x+c*local.y});
        }
        return cs;
    };
    for(auto&r:robots){
        std::vector<const StartZone*> zones;
        for(auto&z:m.startZones)
            if(z.enabled&&z.alliance==r.alliance)
                zones.push_back(&z);
        if(zones.empty()) continue;
        auto cs=corners(r);
        bool anyOk=false; std::string best;
        for(auto*z:zones){
            double c=std::cos(-z->yawDeg*k),
                   sn=std::sin(-z->yawDeg*k);
            std::vector<glm::dvec2> local;
            for(auto&pt:cs){
                glm::dvec2 d=pt-glm::dvec2(z->centerM.x,
                                           z->centerM.y);
                local.push_back({c*d.x-sn*d.y,
                                 sn*d.x+c*d.y});
            }
            std::string why;
            if(z->fullyInside)
                for(auto&lp:local)
                    if(std::abs(lp.x)>z->sizeM.x/2+1e-9||
                       std::abs(lp.y)>z->sizeM.y/2+1e-9)
                        why="not fully inside start zone "+
                            z->name;
            if(why.empty()&&!z->mustTouchEdge.empty()){
                double gap=1e9;
                for(auto&lp:local){
                    double g=z->mustTouchEdge=="MinX"
                        ?lp.x+z->sizeM.x/2
                        :z->mustTouchEdge=="MaxX"
                        ?z->sizeM.x/2-lp.x
                        :z->mustTouchEdge=="MinY"
                        ?lp.y+z->sizeM.y/2
                        :z->sizeM.y/2-lp.y;
                    gap=std::min(gap,g);
                }
                if(gap>z->touchToleranceM)
                    why="not touching "+z->mustTouchEdge+
                        " edge of start zone "+z->name;
            }
            if(why.empty()){ anyOk=true; break; }
            if(best.empty()) best=why;
        }
        if(!anyOk)
            out.push_back((r.label.empty()?r.alliance:r.label)+
                          ": "+best);
    }
    // Pairwise overlap (OBB SAT), if any zone asks for it.
    bool checkOverlap=false;
    for(auto&z:m.startZones)
        if(z.enabled&&z.noOverlap) checkOverlap=true;
    if(checkOverlap)
        for(size_t i=0;i<robots.size();++i)
            for(size_t j=i+1;j<robots.size();++j){
                auto a=corners(robots[i]), b=corners(robots[j]);
                bool separated=false;
                for(double h:{robots[i].headingDeg,
                              robots[j].headingDeg})
                    for(double off:{0.0,90.0}){
                        glm::dvec2 axis{std::cos((h+off)*k),
                                        std::sin((h+off)*k)};
                        double aMin=1e9,aMax=-1e9,
                               bMin=1e9,bMax=-1e9;
                        for(auto&pt:a){
                            double d=glm::dot(pt,axis);
                            aMin=std::min(aMin,d);
                            aMax=std::max(aMax,d); }
                        for(auto&pt:b){
                            double d=glm::dot(pt,axis);
                            bMin=std::min(bMin,d);
                            bMax=std::max(bMax,d); }
                        if(aMax<bMin||bMax<aMin)
                            separated=true;
                    }
                if(!separated)
                    out.push_back(robots[i].label+" overlaps "+
                                  robots[j].label+
                                  " at start");
            }
    return out;
}
std::vector<std::string> ValidateFieldManifestWarnings(const FieldManifest& m) {
    std::vector<std::string> out;
    auto inBounds=[&](glm::dvec3 p){ return p.x>=-1&&p.x<=m.fieldLengthM+1&&p.y>=-1&&p.y<=m.fieldWidthM+1&&p.z>=-1; };
    for (size_t i=0;i<m.scoringZones.size();++i) { auto& z=m.scoringZones[i];
        if (!inBounds(z.centerM))
            out.push_back("zone "+(z.id.empty()?"#"+std::to_string(i):z.id)+" out of bounds");
    }
    for (auto& s:m.pieceSpawners) {
        if (!inBounds(s.positionM))
            out.push_back("piece spawner "+s.name+" out of bounds");
    }
    for (size_t i=0;i<m.pieceSpawns.size();++i) { auto& s=m.pieceSpawns[i];
        if (!inBounds(s.positionM))
            out.push_back("spawn #"+std::to_string(i)+" "+s.typeId+" out of bounds at ("+std::to_string(s.positionM.x)+","+std::to_string(s.positionM.y)+")");
    }
    // Timeline overlaps/gaps are legal (overlays stack)
    // but worth flagging: an accidental overlap changes
    // who can score, a gap leaves gated zones inactive.
    auto& segs=m.matchTiming.segments;
    for (size_t i=0;i<segs.size();++i)
        for (size_t j=i+1;j<segs.size();++j)
            if (segs[i].startS<segs[j].endS&&
                segs[j].startS<segs[i].endS)
                out.push_back("timeline segments "+
                    segs[i].name+" and "+segs[j].name+
                    " overlap (stacked)");
    if (!segs.empty()) {
        std::vector<std::pair<double,double>> spans;
        for (auto& sg:segs) spans.push_back({sg.startS,sg.endS});
        std::sort(spans.begin(),spans.end());
        double covered=spans[0].second;
        for (size_t i=1;i<spans.size();++i) {
            if (spans[i].first>covered+1e-6)
                out.push_back("timeline gap "+
                    std::to_string((int)covered)+"s-"+
                    std::to_string((int)spans[i].first)+
                    "s (gated zones inactive)");
            covered=std::max(covered,spans[i].second);
        }
    }
    return out;
}
bool ValidateFieldManifest(const FieldManifest& m, std::string& e) {
    auto errs=ValidateFieldManifestAll(m);
    if (errs.empty()) return true;
    e=errs[0]; return false;
}
std::vector<std::string> PieceCountMismatchWarnings(const FieldManifest& m) {
    std::vector<std::string> out;
    for (auto& t: m.pieceTypes) {
        if (t.count<=0) continue; // unspecified
        int actual=0; for (auto& s: m.pieceSpawns) if (s.typeId==t.id) ++actual;
        for (auto& g: m.spawnGrids) if (g.typeId==t.id)
            actual+=std::max(0,g.countX)*std::max(0,g.countY);
        if (actual!=t.count)
            out.push_back("piece "+(t.name.empty()?t.id:t.name)+" ("+t.id+
                "): intended count "+std::to_string(t.count)+
                " but "+std::to_string(actual)+" spawn(s) placed");
    }
    return out;
}
bool ParseFieldManifest(const std::string& text, FieldManifest& m, std::string& e) {
    json j; try { j=json::parse(text); } catch(std::exception& ex){ e=ex.what(); return false; }
    m=FieldManifest{};
    m.schemaVersion=j.value("schemaVersion",""); m.seasonName=j.value("seasonName","");
    m.gameRulesId=j.value("gameRulesId",""); m.fieldLengthM=j.value("fieldLengthM",0.0);
    m.fieldWidthM=j.value("fieldWidthM",0.0); m.coordinateFrame=j.value("coordinateFrame","");
    m.visualGlb=j.value("visualGlb",""); m.aprilTagLayout=j.value("aprilTagLayout","");
    m.fallbackStaticManifest=j.value("fallbackStaticManifest","");
    m.carpetMaterial=j.value("carpetMaterial","");
    m.visualOffsetM=Vec(j,"visualOffsetM"); m.visualYawDeg=j.value("visualYawDeg",0.0);
    m.spawnPiecesOnLoad=j.value("spawnPiecesOnLoad",true);
    m.customSpherePhysics=j.value("customSpherePhysics",false);
    if (j.contains("matchTiming")) { auto& t=j["matchTiming"];
        m.matchTiming.autoDurationS=t.value("autoDurationS",15.0);
        m.matchTiming.postAutoGraceS=t.value("postAutoGraceS",0.0);
        m.matchTiming.teleopDurationS=t.value("teleopDurationS",135.0);
        for (auto& s: t.value("segments",json::array())){
            TimelineSegment seg;
            seg.name=s.value("name","");
            seg.phase=s.value("phase","");
            seg.startS=s.value("startS",0.0);
            seg.endS=s.value("endS",0.0);
            seg.activeAlliance=s.value("activeAlliance","");
            if(seg.activeAlliance.empty()){
                // Old game-specific rule names.
                std::string rule=s.value("rule","");
                seg.activeAlliance=
                    rule=="AutoWinnerInactive"?"AutoLoser"
                    :rule=="AutoWinnerActive"?"AutoWinner"
                    :"Both";
            }
            seg.pointsMultiplier=
                s.value("pointsMultiplier",1.0);
            seg.zoneTypeFilter=s.value("zoneTypeFilter","");
            m.matchTiming.segments.push_back(seg);
        }
    }
    for (auto& mp: j.value("mirrorPlanes",json::array())) {
        MirrorPlane plane; plane.name=mp.value("name","");
        plane.pointM=Vec(mp,"pointM"); plane.normal=Vec(mp,"normal",{1,0,0});
        double len=glm::length(plane.normal);
        if(len>1e-9) plane.normal/=len;
        m.mirrorPlanes.push_back(plane);
    }
    for (auto& il: j.value("indicatorLights",json::array())) {
        IndicatorLight o; o.name=il.value("name","");
        o.zoneId=il.value("zoneId",""); o.alliance=il.value("alliance","Blue");
        for (auto& sn: il.value("segmentNames",json::array()))
            o.segmentNames.push_back(sn.get<std::string>());
        if (o.segmentNames.empty()&&!il.value("segmentName","").empty())
            o.segmentNames.push_back(il.value("segmentName",""));
        for (auto& v: il.value("faceTrianglesM",json::array()))
            if (v.is_array()&&v.size()>=3)
                o.faceTrianglesM.push_back({v[0].get<double>(),
                    v[1].get<double>(),v[2].get<double>()});
        o.centerM=Vec(il,"centerM"); o.halfExtentsM=Vec(il,"halfExtentsM",{0.5,0.05,0.05});
        o.yawDeg=il.value("yawDeg",0.0); o.pitchDeg=il.value("pitchDeg",0.0);
        o.rollDeg=il.value("rollDeg",0.0);
        o.flashLastS=il.value("flashLastS",0.0); o.flashHz=il.value("flashHz",2.0);
        o.enabled=il.value("enabled",true);
        m.indicatorLights.push_back(o);
    }
    for (auto& c: j.value("colliders",json::array())) { Collider o;
        o.name=c.value("name",""); o.shape=c.value("shape","Box"); o.material=c.value("material","");
        o.centerM=Vec(c,"centerM"); o.halfExtentsM=Vec(c,"halfExtentsM",{0.5,0.5,0.5});
        o.yawDeg=c.value("yawDeg",0.0); o.pitchDeg=c.value("pitchDeg",0.0);
        o.rollDeg=c.value("rollDeg",0.0); o.radiusM=c.value("radiusM",0.0); o.halfHeightM=c.value("halfHeightM",0.0);
        for (auto&v: c.value("hullVerticesM",json::array()))
            if (v.is_array()&&v.size()>=3)
                o.hullVerticesM.push_back({v[0].get<double>(),
                    v[1].get<double>(),v[2].get<double>()});
        for (auto&part: c.value("subHullsM",json::array())) {
            std::vector<glm::dvec3> verts;
            for (auto&v: part)
                if (v.is_array()&&v.size()>=3)
                    verts.push_back({v[0].get<double>(),
                        v[1].get<double>(),v[2].get<double>()});
            if (!verts.empty()) o.subHullsM.push_back(verts);
        }
        o.group=c.value("group",""); o.hidden=c.value("hidden",false);
        o.compositeType=c.value("compositeType","");
        if (c.contains("compositeParams")&&
            c["compositeParams"].is_object())
            for (auto&[key,value]:c["compositeParams"].items())
                if (value.is_number())
                    o.compositeParams[key]=value.get<double>();
        if (!o.compositeType.empty()) {
            // Parameters are authoritative: regenerate the
            // parts so stored sub-hulls can never disagree
            // with the type/params/half-size that made them.
            std::string regenNote;
            RegenerateParametricCollider(o,regenNote);
        }
        o.oneWay=c.value("oneWay",false);
        o.oneWayYawDeg=c.value("oneWayYawDeg",0.0);
        o.oneWayPitchDeg=c.value("oneWayPitchDeg",-90.0);
        o.oneWayAppliesTo=c.value("oneWayAppliesTo","Pieces");
        m.colliders.push_back(o); }
    for (auto& t: j.value("gamePieceTypes",json::array())) { PieceType o;
        o.id=t.value("id",""); o.name=t.value("name",o.id);
        o.shape=t.value("shape","Sphere"); o.material=t.value("material","");
        o.diameterM=t.value("diameterM",0.15); o.massKg=t.value("massKg",0.22);
        o.friction=t.value("friction",0.65); o.restitution=t.value("restitution",0.35);
        o.complianceK=t.value("complianceK",45000.0); o.colorRgb=Vec(t,"colorRgb",{1,0.78,0.10});
        o.sizeM=Vec(t,"sizeM"); o.count=t.value("count",0);
        for (auto& sub: t.value("subShapes",json::array())) { PieceSubShape o2;
            o2.shape=sub.value("shape","Box"); o2.offsetM=Vec(sub,"offsetM");
            o2.sizeM=Vec(sub,"sizeM",{0.1,0.1,0.1});
            o2.radiusM=sub.value("radiusM",0.05);
            o2.topRadiusM=sub.value("topRadiusM",0.02);
            o2.yawDeg=sub.value("yawDeg",0.0);
            o.subShapes.push_back(o2); }
        o.sizeToleranceM=t.value("sizeToleranceM",0.0);
        o.sizeMinM=t.value("sizeMinM",0.0); o.sizeMaxM=t.value("sizeMaxM",0.0);
        m.pieceTypes.push_back(o); }
    for (auto& s: j.value("pieceSpawns",json::array()))
        m.pieceSpawns.push_back({s.value("typeId",""),Vec(s,"positionM"),
                                 s.value("name","")});
    for (auto& g: j.value("spawnGrids",json::array())) { SpawnGrid o;
        o.name=g.value("name",""); o.typeId=g.value("typeId","");
        o.positionM=Vec(g,"positionM"); o.anchor=g.value("anchor","Center");
        o.yawDeg=g.value("yawDeg",0.0);
        o.spacingXM=g.value("spacingXM",0.3); o.spacingYM=g.value("spacingYM",0.3);
        o.countX=g.value("countX",1); o.countY=g.value("countY",1);
        m.spawnGrids.push_back(o); }
    for (auto& h: j.value("pieceSpawners",json::array())) {
        PieceSpawner o;
        o.name=h.value("name",""); o.typeId=h.value("typeId","");
        o.positionM=Vec(h,"positionM",{0,0,0.3});
        o.spawnAreaSizeM=Vec(h,"spawnAreaSizeM",{0.6,0.6,0.6});
        o.yawDeg=h.value("yawDeg",0.0);
        o.pitchDeg=h.value("pitchDeg",0.0);
        o.rollDeg=h.value("rollDeg",0.0);
        o.spawnEvent=h.value("spawnEvent","");
        o.addEvent=h.value("addEvent","");
        o.capacity=h.value("capacity",0);
        o.startingStock=h.value("startingStock",0);
        o.enabled=h.value("enabled",true);
        m.pieceSpawners.push_back(o); }
    for (auto& h: j.value("startZones",json::array())) {
        StartZone o;
        o.name=h.value("name",""); o.alliance=h.value("alliance","Blue");
        o.centerM=Vec(h,"centerM"); o.sizeM=Vec(h,"sizeM",{1,3,0.1});
        o.yawDeg=h.value("yawDeg",0.0);
        o.fullyInside=h.value("fullyInside",true);
        o.mustTouchEdge=h.value("mustTouchEdge","");
        o.touchToleranceM=h.value("touchToleranceM",0.02);
        o.noOverlap=h.value("noOverlap",true);
        o.enabled=h.value("enabled",true);
        m.startZones.push_back(o); }
    for (auto& z: j.value("scoringZones",json::array())) { ScoringZone o;
        o.id=z.value("id",""); o.name=z.value("name",o.id);
        o.alliance=z.value("alliance",""); o.type=z.value("type","");
        o.shape=z.value("shape","Box"); o.centerM=Vec(z,"centerM");
        o.halfExtentsM=Vec(z,"halfExtentsM",{0.5,0.5,0.5}); o.entryPlaneNormal=Vec(z,"entryPlaneNormal",{0,0,-1});
        o.radiusM=z.value("radiusM",0.0); o.halfHeightM=z.value("halfHeightM",0.0);
        o.yawDeg=z.value("yawDeg",0.0);
        o.minRobotZHeightM=z.value("minRobotZHeightM",0.0); o.cooldownS=z.value("cooldownS",0.5);
        o.requireEntryDirection=z.value("requireEntryDirection",false);
        o.gatedByTimeline=z.value("gatedByTimeline",false);
        o.evalAtEndOfPhase=z.value("evalAtEndOfPhase",false);
        if (z.contains("points")) { o.pointsAuto=z["points"].value("auto",0);
            o.pointsTeleop=z["points"].value("teleop",0); o.pointsEndgame=z["points"].value("endgame",0); }
        o.onScorePieceAction=z.value("onScorePieceAction","Keep");
        o.exitPositionM=Vec(z,"exitPositionM"); o.exitVelocityMps=Vec(z,"exitVelocityMps");
        m.scoringZones.push_back(o); }
    if (j.contains("allianceStations"))
        for (auto& [k,v]: j["allianceStations"].items()) {
            AllianceStationPose p; p.hasStartPose=v.value("hasStartPose",true); p.xM=v.value("xM",0.0); p.yM=v.value("yM",0.0);
            p.headingDeg=v.value("headingDeg",0.0);
            p.camXM=v.value("camXM",p.xM); p.camYM=v.value("camYM",p.yM);
            p.camZM=v.value("camZM",1.6); p.camHeadingDeg=v.value("camHeadingDeg",p.headingDeg);
            p.camPitchDeg=v.value("camPitchDeg",-8.0); p.camFovDeg=v.value("camFovDeg",60.0);
            m.allianceStations[k]=p; }
    return ValidateFieldManifest(m,e);
}
bool LoadFieldManifest(const std::string& path, FieldManifest& m, std::string& e) {
    std::ifstream f(path); if(!f){ e="cannot open "+path; return false; }
    std::stringstream ss; ss<<f.rdbuf(); return ParseFieldManifest(ss.str(),m,e);
}
std::string SerializeFieldManifest(const FieldManifest& m) {
    json j; j["schemaVersion"]=m.schemaVersion; j["seasonName"]=m.seasonName;
    j["gameRulesId"]=m.gameRulesId; j["fieldLengthM"]=m.fieldLengthM; j["fieldWidthM"]=m.fieldWidthM;
    j["coordinateFrame"]=m.coordinateFrame; j["visualGlb"]=m.visualGlb;
    j["aprilTagLayout"]=m.aprilTagLayout; j["fallbackStaticManifest"]=m.fallbackStaticManifest;
    j["carpetMaterial"]=m.carpetMaterial;
    j["visualOffsetM"]=VecJ(m.visualOffsetM); j["visualYawDeg"]=m.visualYawDeg;
    j["spawnPiecesOnLoad"]=m.spawnPiecesOnLoad;
    j["customSpherePhysics"]=m.customSpherePhysics;
    json t; t["autoDurationS"]=m.matchTiming.autoDurationS; t["postAutoGraceS"]=m.matchTiming.postAutoGraceS;
    t["teleopDurationS"]=m.matchTiming.teleopDurationS; t["segments"]=json::array();
    for(auto&s:m.matchTiming.segments) t["segments"].push_back({{"name",s.name},{"phase",s.phase},
        {"startS",s.startS},{"endS",s.endS},
        {"activeAlliance",s.activeAlliance},
        {"pointsMultiplier",s.pointsMultiplier},
        {"zoneTypeFilter",s.zoneTypeFilter}});
    j["matchTiming"]=t;
    j["mirrorPlanes"]=json::array();
    for(auto&mp:m.mirrorPlanes) j["mirrorPlanes"].push_back(
        {{"name",mp.name},{"pointM",VecJ(mp.pointM)},
         {"normal",VecJ(mp.normal)}});
    j["indicatorLights"]=json::array();
    for(auto&o:m.indicatorLights) j["indicatorLights"].push_back(
        {{"name",o.name},{"zoneId",o.zoneId},{"alliance",o.alliance},
         {"segmentNames",o.segmentNames},
         {"faceTrianglesM",[&]{ json a=json::array();
             for(auto&v:o.faceTrianglesM) a.push_back(VecJ(v));
             return a; }()},
         {"centerM",VecJ(o.centerM)},{"halfExtentsM",VecJ(o.halfExtentsM)},
         {"yawDeg",o.yawDeg},{"pitchDeg",o.pitchDeg},{"rollDeg",o.rollDeg},
         {"flashLastS",o.flashLastS},{"flashHz",o.flashHz},
         {"enabled",o.enabled}});
    j["colliders"]=json::array();
    for(auto&c:m.colliders){ json cj={{"name",c.name},{"shape",c.shape},{"material",c.material},
        {"centerM",VecJ(c.centerM)},{"halfExtentsM",VecJ(c.halfExtentsM)},{"yawDeg",c.yawDeg},
        {"pitchDeg",c.pitchDeg},{"rollDeg",c.rollDeg},
        {"radiusM",c.radiusM},{"halfHeightM",c.halfHeightM},{"group",c.group}};
        if(c.hidden) cj["hidden"]=true;
        if(!c.compositeType.empty()){
            cj["compositeType"]=c.compositeType;
            cj["compositeParams"]=json::object();
            for(auto&[key,value]:c.compositeParams)
                cj["compositeParams"][key]=value;
        }
        if(c.oneWay){ cj["oneWay"]=true;
            cj["oneWayYawDeg"]=c.oneWayYawDeg;
            cj["oneWayPitchDeg"]=c.oneWayPitchDeg;
            cj["oneWayAppliesTo"]=c.oneWayAppliesTo; }
        if(!c.hullVerticesM.empty()){
            cj["hullVerticesM"]=json::array();
            for(auto&v:c.hullVerticesM)
                cj["hullVerticesM"].push_back(VecJ(v));
        }
        if(!c.subHullsM.empty()){
            cj["subHullsM"]=json::array();
            for(auto&part:c.subHullsM){
                json pj=json::array();
                for(auto&v:part) pj.push_back(VecJ(v));
                cj["subHullsM"].push_back(pj);
            }
        }
        j["colliders"].push_back(cj); }
    j["gamePieceTypes"]=json::array();
    for(auto&t2:m.pieceTypes){ json subs=json::array();
        for(auto&sub:t2.subShapes) subs.push_back({{"shape",sub.shape},
            {"offsetM",VecJ(sub.offsetM)},{"sizeM",VecJ(sub.sizeM)},
            {"radiusM",sub.radiusM},{"topRadiusM",sub.topRadiusM},{"yawDeg",sub.yawDeg}});
        j["gamePieceTypes"].push_back({{"id",t2.id},{"name",t2.name.empty()?t2.id:t2.name},
        {"subShapes",subs},
        {"shape",t2.shape},{"material",t2.material},
        {"diameterM",t2.diameterM},{"sizeM",VecJ(t2.sizeM)},{"count",t2.count},
        {"sizeToleranceM",t2.sizeToleranceM},{"sizeMinM",t2.sizeMinM},{"sizeMaxM",t2.sizeMaxM},
        {"massKg",t2.massKg},{"friction",t2.friction},{"restitution",t2.restitution},
        {"complianceK",t2.complianceK},{"colorRgb",VecJ(t2.colorRgb)}}); }
    j["pieceSpawns"]=json::array();
    for(auto&s:m.pieceSpawns) j["pieceSpawns"].push_back({{"typeId",s.typeId},{"name",s.name},{"positionM",VecJ(s.positionM)}});
    j["spawnGrids"]=json::array();
    for(auto&g:m.spawnGrids) j["spawnGrids"].push_back({{"name",g.name},{"typeId",g.typeId},
        {"positionM",VecJ(g.positionM)},{"anchor",g.anchor},{"yawDeg",g.yawDeg},
        {"spacingXM",g.spacingXM},{"spacingYM",g.spacingYM},
        {"countX",g.countX},{"countY",g.countY}});
    j["pieceSpawners"]=json::array();
    for(auto&h:m.pieceSpawners)
        j["pieceSpawners"].push_back({{"name",h.name},
            {"typeId",h.typeId},
            {"positionM",VecJ(h.positionM)},
            {"spawnAreaSizeM",VecJ(h.spawnAreaSizeM)},
            {"yawDeg",h.yawDeg},{"pitchDeg",h.pitchDeg},
            {"rollDeg",h.rollDeg},{"spawnEvent",h.spawnEvent},{"addEvent",h.addEvent},
            {"capacity",h.capacity},
            {"startingStock",h.startingStock},
            {"enabled",h.enabled}});
    j["startZones"]=json::array();
    for(auto&h:m.startZones)
        j["startZones"].push_back({{"name",h.name},
            {"alliance",h.alliance},
            {"centerM",VecJ(h.centerM)},{"sizeM",VecJ(h.sizeM)},
            {"yawDeg",h.yawDeg},{"fullyInside",h.fullyInside},
            {"mustTouchEdge",h.mustTouchEdge},
            {"touchToleranceM",h.touchToleranceM},
            {"noOverlap",h.noOverlap},{"enabled",h.enabled}});
    j["scoringZones"]=json::array();
    for(auto&z:m.scoringZones) j["scoringZones"].push_back({{"id",z.id},{"name",z.name.empty()?z.id:z.name},{"alliance",z.alliance},{"type",z.type},
        {"shape",z.shape},{"centerM",VecJ(z.centerM)},{"halfExtentsM",VecJ(z.halfExtentsM)},
        {"entryPlaneNormal",VecJ(z.entryPlaneNormal)},{"radiusM",z.radiusM},{"halfHeightM",z.halfHeightM},{"yawDeg",z.yawDeg},
        {"minRobotZHeightM",z.minRobotZHeightM},{"cooldownS",z.cooldownS},
        {"requireEntryDirection",z.requireEntryDirection},{"gatedByTimeline",z.gatedByTimeline},
        {"evalAtEndOfPhase",z.evalAtEndOfPhase},
        {"points",{{"auto",z.pointsAuto},{"teleop",z.pointsTeleop},{"endgame",z.pointsEndgame}}},
        {"onScorePieceAction",z.onScorePieceAction},{"exitPositionM",VecJ(z.exitPositionM)},
        {"exitVelocityMps",VecJ(z.exitVelocityMps)}});
    j["allianceStations"]=json::object();
    for(auto&[k,v]:m.allianceStations) j["allianceStations"][k]={{"hasStartPose",v.hasStartPose},{"xM",v.xM},{"yM",v.yM},{"headingDeg",v.headingDeg},
        {"camXM",v.camXM},{"camYM",v.camYM},{"camZM",v.camZM},
        {"camHeadingDeg",v.camHeadingDeg},{"camPitchDeg",v.camPitchDeg},{"camFovDeg",v.camFovDeg}};
    return j.dump(2);
}
}
