
#include "Field/PieceManager.h"
#include <glm/geometric.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <algorithm>
#include <cmath>
#include <cstdint>
namespace FRCBananaSim::Field {
ResolvedPieceConfig ResolvePieceConfig(const PieceType& t){
    ResolvedPieceConfig c;
    c.typeId=t.id; c.name=t.name.empty()?t.id:t.name;
    c.shape=t.shape.empty()?"Sphere":t.shape; c.material=t.material;
    c.diameterM=t.diameterM>0?t.diameterM:0.15;
    c.sizeM=t.EffectiveSizeM();
    c.massKg=t.massKg; c.friction=t.friction; c.restitution=t.restitution;
    c.complianceK=t.complianceK; c.colorRgb=t.colorRgb;
    c.intendedCount=t.count;
    c.sizeMinM=t.SizeMinM(); c.sizeMaxM=t.SizeMaxM();
    c.subShapes=t.subShapes;
    return c;
}
PieceManager::PieceManager(const FieldManifest& m): manifest_(m){
    spawnerStates_.resize(m.pieceSpawners.size());
    for(size_t i=0;i<m.pieceSpawners.size();++i)
        spawnerStates_[i].stock=
            m.pieceSpawners[i].startingStock;
    for(auto&t:m.pieceTypes) configs_[t.id]=ResolvePieceConfig(t);
    if(!m.spawnPiecesOnLoad){ startingPieceCount_=0; return; }
    for(auto&s:m.pieceSpawns) SpawnPiece(s.typeId,s.positionM);
    // Persistent spawn grids expand to pieces at load.
    for(auto&g:m.spawnGrids)
        for(auto&pos:ExpandSpawnGrid(g)) SpawnPiece(g.typeId,pos);
    // Intended count with no placed spawns: lay out a centered grid
    // so the count in the pack actually puts pieces on the field.
    for(auto&t:m.pieceTypes){
        if(t.count<=0||ActualCount(t.id)>0) continue;
        auto cfg=ConfigFor(t.id);
        int cols=(int)std::ceil(std::sqrt((double)t.count));
        double spacing=std::max(cfg.sizeM.x,cfg.sizeM.y)*1.5+0.05;
        for(int i=0;i<t.count;++i){
            double x=m.fieldLengthM/2+(i%cols-(cols-1)/2.0)*spacing;
            double y=m.fieldWidthM/2+(i/cols-(t.count/cols)/2.0)*spacing;
            SpawnPiece(t.id,{x,y,0}); // z auto = resting height
        }
    }
    startingPieceCount_=(int)pieces_.size();
}
ResolvedPieceConfig PieceManager::ConfigFor(const std::string& typeId) const {
    auto it=configs_.find(typeId);
    if(it!=configs_.end()) return it->second;
    ResolvedPieceConfig c; c.typeId=typeId; c.name=typeId; return c;
}
int PieceManager::IntendedCount(const std::string& typeId) const {
    return ConfigFor(typeId).intendedCount;
}
int PieceManager::ActualCount(const std::string& typeId) const {
    int n=0; for(auto&p:pieces_) if(p.typeId==typeId) ++n; return n;
}
std::vector<std::string> PieceManager::CountMismatchWarnings() const {
    if(!manifest_.spawnPiecesOnLoad) return {};
    // Against actual managed pieces (count-only types were laid out
    // in the constructor, so they no longer mismatch).
    std::vector<std::string> out;
    for(auto&[id,cfg]:configs_){
        if(cfg.intendedCount<=0) continue;
        int actual=ActualCount(id);
        if(actual!=cfg.intendedCount)
            out.push_back("piece "+cfg.name+" ("+id+"): intended count "+
                std::to_string(cfg.intendedCount)+" but "+
                std::to_string(actual)+" spawn(s) placed");
    }
    return out;
}
void PieceManager::ResetToStartingLayout(){
    // Fed pieces leave with the reset (host destroys their
    // bodies); station clocks/caps/gates restart.
    pieces_.resize((size_t)startingPieceCount_);
    nextId_=startingPieceCount_;
    spawnerStates_.assign(manifest_.pieceSpawners.size(),
                          PieceSpawnerState{});
    for(size_t i=0;i<manifest_.pieceSpawners.size();++i)
        spawnerStates_[i].stock=
            manifest_.pieceSpawners[i].startingStock;
    for(auto&p:pieces_){ p.stored=false; p.launched=false; p.intaking=false;
        p.state.active=true; p.state.pos=p.spawn; p.state.prevPos=p.spawn; p.speedMps=0;
        if(onBodyReset) onBodyReset(p); }
}
ManagedPiece& PieceManager::SpawnPiece(const std::string& typeId, glm::dvec3 pos){
    ManagedPiece p; p.state.id=nextId_++; p.typeId=typeId;
    p.config=ConfigFor(typeId);
    // Deterministic seeded size variation within tolerance:
    // same pack + same spawn order = same sizes every run.
    if(p.config.sizeMaxM>p.config.sizeMinM&&p.config.diameterM>0){
        uint64_t h=0x9E3779B97F4A7C15ull*(uint64_t)(p.state.id+1)+2352ull;
        h=(h^(h>>30))*0xBF58476D1CE4E5B9ull;
        h=(h^(h>>27))*0x94D049BB133111EBull; h^=h>>31;
        double u=(h>>11)*(1.0/9007199254740992.0); // [0,1)
        double varied=p.config.sizeMinM+
            u*(p.config.sizeMaxM-p.config.sizeMinM);
        double scale=varied/p.config.diameterM;
        p.config.diameterM=varied;
        p.config.sizeM*=scale;
        for(auto&sub:p.config.subShapes){
            sub.offsetM*=scale; sub.sizeM*=scale;
            sub.radiusM*=scale; sub.topRadiusM*=scale; }
    }
    if(pos.z<=0) pos.z=p.config.RestHeightM();
    p.spawn=pos; p.state.pos=pos; p.state.prevPos=pos;
    pieces_.push_back(p); return pieces_.back();
}
void PieceManager::RecoverOutOfBounds(const FieldManifest& m){
    for(auto&p:pieces_){
        if(p.state.pos.x<-2||p.state.pos.x>m.fieldLengthM+2||p.state.pos.y<-2||
           p.state.pos.y>m.fieldWidthM+2||p.state.pos.z<-1){
            p.state.pos=p.spawn; p.state.prevPos=p.spawn; p.state.active=true;
            if(onBodyReset) onBodyReset(p); } }
}

bool PieceManager::AddToSpawner(int spawnerIndex,int count){
    if(spawnerIndex<0||
       spawnerIndex>=(int)spawnerStates_.size()||count<=0)
        return false;
    const auto& sp=manifest_.pieceSpawners[spawnerIndex];
    if(!sp.enabled) return false;
    auto& st=spawnerStates_[spawnerIndex];
    int room=sp.capacity>0
        ?std::max(0,sp.capacity-st.stock):count;
    int added=std::min(count,room);
    st.stock+=added;
    return added>0;
}
namespace {
// Spawner local frame (NWU): yaw around Z up, pitch
// raises +X, roll raises +Y - same convention as
// colliders/preview.
glm::dmat3 SpawnerRotation(const PieceSpawner& sp){
    const double k=3.141592653589793/180.0;
    glm::dmat4 r=glm::rotate(glm::dmat4(1.0),sp.yawDeg*k,
                             glm::dvec3(0,0,1));
    r=glm::rotate(r,-sp.pitchDeg*k,glm::dvec3(0,1,0));
    r=glm::rotate(r,sp.rollDeg*k,glm::dvec3(1,0,0));
    return glm::dmat3(r);
}
} // namespace
glm::dvec3 PieceManager::ClampToSpawnArea(
        int spawnerIndex, glm::dvec3 requestedM) const {
    if(spawnerIndex<0||
       spawnerIndex>=(int)manifest_.pieceSpawners.size())
        return requestedM;
    const auto& sp=manifest_.pieceSpawners[spawnerIndex];
    auto cfg=ConfigFor(sp.typeId);
    glm::dmat3 rot=SpawnerRotation(sp);
    glm::dvec3 local=glm::transpose(rot)*
        (requestedM-sp.positionM);
    for(int a=0;a<3;++a){
        double room=sp.spawnAreaSizeM[a]/2-cfg.sizeM[a]/2;
        local[a]=room<=0?0.0
            :std::clamp(local[a],-room,room);
    }
    return sp.positionM+rot*local;
}
std::vector<SpawnerSpawnEvent>
PieceManager::SpawnFromSpawner(int spawnerIndex,
                               glm::dvec3 velocityMps,
                               std::optional<glm::dvec3> positionM,
                               bool randomPosition){
    std::vector<SpawnerSpawnEvent> events;
    if(spawnerIndex<0||
       spawnerIndex>=(int)spawnerStates_.size())
        return events;
    const auto& sp=manifest_.pieceSpawners[spawnerIndex];
    auto& st=spawnerStates_[spawnerIndex];
    if(!sp.enabled||st.stock<=0) return events;
    glm::dvec3 pos=sp.positionM;
    if(randomPosition){
        auto cfg0=ConfigFor(sp.typeId);
        glm::dvec3 local(0.0);
        for(int a=0;a<3;++a){
            double room=std::max(0.0,
                sp.spawnAreaSizeM[a]/2-cfg0.sizeM[a]/2);
            std::uniform_real_distribution<double> dist(
                -room,room);
            local[a]=dist(rng_);
        }
        pos=sp.positionM+SpawnerRotation(sp)*local;
    }else if(positionM){
        pos=ClampToSpawnArea(spawnerIndex,*positionM);
    }
    auto cfg=ConfigFor(sp.typeId);
    double radius=std::max({cfg.sizeM.x,cfg.sizeM.y,
                            cfg.sizeM.z})*0.5;
    // Blocked spawn point: wait, stock untouched.
    for(auto&p:pieces_){
        if(!p.state.active||p.stored) continue;
        double pr=std::max({p.config.sizeM.x,
            p.config.sizeM.y,p.config.sizeM.z})*0.5;
        if(glm::distance(p.state.pos,pos)<
           (radius+pr)*0.9)
            return events;
    }
    ManagedPiece& piece=SpawnPiece(sp.typeId,pos);
    piece.spawnerIndex=spawnerIndex;
    --st.stock; ++st.spawnedCount;
    SpawnerSpawnEvent ev;
    ev.spawnerIndex=spawnerIndex;
    ev.pieceIndex=(int)pieces_.size()-1;
    ev.positionM=pos;
    ev.velocityMps=velocityMps;
    events.push_back(ev);
    return events;
}
std::vector<SpawnerSpawnEvent>
PieceManager::FireEvent(const std::string& name,
                        glm::dvec3 velocityMps,
                        std::optional<glm::dvec3> positionM,
                        bool randomPosition){
    std::vector<SpawnerSpawnEvent> events;
    if(name.empty()) return events;
    for(size_t i=0;i<manifest_.pieceSpawners.size();++i){
        const auto& sp=manifest_.pieceSpawners[i];
        if(!sp.enabled) continue;
        if(sp.addEvent==name) AddToSpawner((int)i);
        if(sp.spawnEvent==name){
            auto evs=SpawnFromSpawner((int)i,velocityMps,
                                      positionM,
                                      randomPosition);
            events.insert(events.end(),evs.begin(),evs.end());
        }
    }
    return events;
}
}
