
#include "Field/PieceManager.h"
#include <glm/geometric.hpp>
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
    hpStates_.resize(m.humanPlayerStations.size());
    for(size_t i=0;i<m.humanPlayerStations.size();++i)
        hpStates_[i].nextFeedS=
            m.humanPlayerStations[i].startDelayS;
    for(auto&t:m.pieceTypes) configs_[t.id]=ResolvePieceConfig(t);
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
    hpStates_.assign(manifest_.humanPlayerStations.size(),
                     HumanPlayerStationState{});
    for(size_t i=0;i<manifest_.humanPlayerStations.size();++i)
        hpStates_[i].nextFeedS=
            manifest_.humanPlayerStations[i].startDelayS;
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
    for(auto&p:pieces_)
        if(p.state.pos.x<-2||p.state.pos.x>m.fieldLengthM+2||p.state.pos.y<-2||
           p.state.pos.y>m.fieldWidthM+2||p.state.pos.z<-1){
            p.state.pos=p.spawn; p.state.prevPos=p.spawn; p.state.active=true;
            if(onBodyReset) onBodyReset(p); }
}

std::vector<HumanPlayerFeedEvent>
PieceManager::UpdateHumanPlayerStations(double dtS){
    std::vector<HumanPlayerFeedEvent> events;
    if(dtS<=0) return events;
    for(size_t i=0;i<manifest_.humanPlayerStations.size();++i){
        const auto& st=manifest_.humanPlayerStations[i];
        auto& hs=hpStates_[i];
        hs.elapsedS+=dtS;
        if(hs.gateOpen&&hs.elapsedS>=hs.gateCloseS)
            hs.gateOpen=false;
        if(!st.enabled) continue;
        if(st.maxBalls>0&&hs.fedCount>=st.maxBalls) continue;
        if(hs.elapsedS<hs.nextFeedS) continue;
        auto cfg=ConfigFor(st.typeId);
        double radius=std::max({cfg.sizeM.x,cfg.sizeM.y,
                                cfg.sizeM.z})*0.5;
        glm::dvec3 drop=HumanPlayerDropPositionM(st,radius);
        // Blocked drop point: a piece is still sitting where
        // the next one would appear. Wait, do not stack
        // pieces inside each other or burn the cap.
        bool blocked=false;
        for(auto&p:pieces_){
            if(!p.state.active||p.stored) continue;
            double pr=std::max({p.config.sizeM.x,
                p.config.sizeM.y,p.config.sizeM.z})*0.5;
            if(glm::distance(p.state.pos,drop)<(radius+pr)*0.9){
                blocked=true; break; }
        }
        if(blocked) continue;
        ManagedPiece& piece=SpawnPiece(st.typeId,drop);
        piece.alliance=st.alliance;
        piece.humanPlayerStation=(int)i;
        glm::dvec3 vel=HumanPlayerForwardNwu(st)*
            st.dropVelocityMps;
        HumanPlayerFeedEvent ev;
        ev.stationIndex=(int)i;
        ev.pieceIndex=(int)pieces_.size()-1;
        ev.positionM=drop; ev.velocityMps=vel;
        events.push_back(ev);
        ++hs.fedCount;
        hs.gateOpen=true;
        hs.gateCloseS=hs.elapsedS+st.gateOpenDurationS;
        // Rate paces feeds; the gate cycle (open + closed
        // interval) can pace them slower, never faster.
        double period=std::max(1.0/st.feedRatePerSec,
            st.gateOpenDurationS+st.gateIntervalS);
        hs.nextFeedS=hs.elapsedS+period;
    }
    return events;
}
}
