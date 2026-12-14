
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
    for(size_t i=0;i<m.humanPlayerStations.size();++i){
        hpStates_[i].nextFeedS=
            m.humanPlayerStations[i].startDelayS;
        hpStates_[i].gateOpen=
            m.humanPlayerStations[i].gateStartsOpen;
    }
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
    for(size_t i=0;i<manifest_.humanPlayerStations.size();++i){
        hpStates_[i].nextFeedS=
            manifest_.humanPlayerStations[i].startDelayS;
        hpStates_[i].gateOpen=
            manifest_.humanPlayerStations[i].gateStartsOpen;
    }
    for(auto&p:pieces_){ p.stored=false; p.launched=false; p.intaking=false;
        p.liftStation=-1; p.liftProgress=0; p.liftCooldownS=0;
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
        if(p.liftStation>=0) continue; // carried, not lost
        if(p.state.pos.x<-2||p.state.pos.x>m.fieldLengthM+2||p.state.pos.y<-2||
           p.state.pos.y>m.fieldWidthM+2||p.state.pos.z<-1){
            p.state.pos=p.spawn; p.state.prevPos=p.spawn; p.state.active=true;
            if(onBodyReset) onBodyReset(p); } }
}

int PieceManager::FireEvent(const std::string& name){
    if(name.empty()) return 0;
    int reacted=0;
    for(size_t i=0;i<manifest_.humanPlayerStations.size();++i){
        const auto& st=manifest_.humanPlayerStations[i];
        if(!st.enabled) continue;
        if(st.gateOpenEvent==name){
            hpStates_[i].gateOpen=true; ++reacted;
        }else if(st.gateCloseEvent==name){
            hpStates_[i].gateOpen=false; ++reacted;
        }
    }
    return reacted;
}
bool PieceManager::SetStationGateOpen(int stationIndex,
                                      bool open){
    if(stationIndex<0||
       stationIndex>=(int)hpStates_.size()) return false;
    hpStates_[stationIndex].gateOpen=open;
    return true;
}
std::vector<HumanPlayerFeedEvent>
PieceManager::UpdateHumanPlayerStations(double dtS){
    std::vector<HumanPlayerFeedEvent> events;
    if(dtS<=0) return events;
    for(auto&p:pieces_)
        if(p.liftCooldownS>0) p.liftCooldownS-=dtS;
    for(size_t i=0;i<manifest_.humanPlayerStations.size();++i){
        const auto& st=manifest_.humanPlayerStations[i];
        auto& hs=hpStates_[i];
        hs.elapsedS+=dtS;
        // Event-driven gates latch; only auto-cycle gates
        // close themselves after gateOpenDurationS.
        if(!HumanPlayerEventDriven(st)&&hs.gateOpen&&
           hs.elapsedS>=hs.gateCloseS)
            hs.gateOpen=false;
        if(!st.enabled) continue;
        if(st.intakeEnabled){
            // --- Return intake + lift queue ---
            auto cfg=ConfigFor(st.typeId);
            double radius=std::max({cfg.sizeM.x,cfg.sizeM.y,
                                    cfg.sizeM.z})*0.5;
            glm::dvec3 staging=
                HumanPlayerDropPositionM(st,radius);
            glm::dvec3 path=staging-st.intakePositionM;
            double pathLen=glm::length(path);
            if(pathLen<1e-6) continue;
            double spacing=std::clamp(
                (2*radius+0.02)/pathLen,0.02,1.0);
            int capacity=st.queueCapacity>0
                ?st.queueCapacity
                :std::max(1,(int)std::floor(1.0/spacing));
            // Capture: matching piece fully in the intake
            // box (station-local frame), queue not full.
            glm::dvec3 fwd=HumanPlayerForwardNwu(st);
            glm::dvec3 side{-fwd.y,fwd.x,0};
            if((int)hs.liftQueue.size()<capacity)
                for(size_t pi=0;pi<pieces_.size();++pi){
                    auto&pc=pieces_[pi];
                    if(!pc.state.active||pc.stored||
                       pc.intaking||pc.liftStation>=0||
                       pc.liftCooldownS>0||
                       pc.typeId!=st.typeId) continue;
                    glm::dvec3 d=pc.state.pos-
                        st.intakePositionM;
                    if(std::abs(glm::dot(d,fwd))<=
                           st.intakeDepthM/2&&
                       std::abs(glm::dot(d,side))<=
                           st.intakeWidthM/2&&
                       std::abs(d.z)<=st.intakeHeightM/2){
                        pc.liftStation=(int)i;
                        pc.liftProgress=0;
                        pc.launched=false;
                        hs.liftQueue.push_back((int)pi);
                        if((int)hs.liftQueue.size()>=capacity)
                            break;
                    }
                }
            // Advance: liftTimeS for the full path, never
            // passing the piece ahead (one spacing behind).
            double step=dtS/std::max(0.01,st.liftTimeS);
            for(size_t q=0;q<hs.liftQueue.size();++q){
                auto&pc=pieces_[hs.liftQueue[q]];
                double cap=q==0?1.0
                    :pieces_[hs.liftQueue[q-1]].liftProgress
                        -spacing;
                pc.liftProgress=std::clamp(
                    std::min(cap,pc.liftProgress+step),
                    0.0,1.0);
                pc.state.prevPos=pc.state.pos;
                pc.state.pos=st.intakePositionM+
                    path*pc.liftProgress;
                pc.speedMps=pathLen/
                    std::max(0.01,st.liftTimeS);
            }
            // Release the front piece only while the gate
            // is open; it exits gently, never shot.
            if(hs.gateOpen&&!hs.liftQueue.empty()&&
               pieces_[hs.liftQueue[0]].liftProgress>=1.0){
                int pi=hs.liftQueue[0];
                hs.liftQueue.erase(hs.liftQueue.begin());
                auto&pc=pieces_[pi];
                pc.liftStation=-1; pc.liftProgress=0;
                pc.liftCooldownS=1.0;
                pc.alliance=st.alliance;
                pc.humanPlayerStation=(int)i;
                pc.state.pos=staging;
                HumanPlayerFeedEvent ev;
                ev.stationIndex=(int)i; ev.pieceIndex=pi;
                ev.positionM=staging;
                ev.velocityMps=fwd*st.dropVelocityMps;
                ev.releasedExisting=true;
                events.push_back(ev);
                ++hs.fedCount;
            }
            continue; // intake stations never spawn-feed
        }
        // Event-driven spawn feeding runs only while the
        // gate is open (coral/note style).
        if(HumanPlayerEventDriven(st)&&!hs.gateOpen)
            continue;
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
        if(!HumanPlayerEventDriven(st)){
            hs.gateOpen=true;
            hs.gateCloseS=hs.elapsedS+st.gateOpenDurationS;
        }
        // Rate paces feeds; the gate cycle (open + closed
        // interval) can pace them slower, never faster.
        // Event-driven: rate alone paces while open.
        double period=HumanPlayerEventDriven(st)
            ?1.0/st.feedRatePerSec
            :std::max(1.0/st.feedRatePerSec,
                st.gateOpenDurationS+st.gateIntervalS);
        hs.nextFeedS=hs.elapsedS+period;
    }
    return events;
}
}
