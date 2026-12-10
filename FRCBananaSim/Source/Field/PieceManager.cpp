
#include "Field/PieceManager.h"
namespace FRCBananaSim::Field {
PieceManager::PieceManager(const FieldManifest& m){
    for(auto&s:m.pieceSpawns){ ManagedPiece p; p.state.id=nextId_++;
        p.typeId=s.typeId; p.spawn=s.positionM; p.state.pos=s.positionM; p.state.prevPos=s.positionM;
        pieces_.push_back(p); }
}
void PieceManager::ResetToStartingLayout(){
    for(auto&p:pieces_){ p.stored=false; p.launched=false; p.intaking=false;
        p.state.active=true; p.state.pos=p.spawn; p.state.prevPos=p.spawn; p.speedMps=0;
        if(onBodyReset) onBodyReset(p); }
}
ManagedPiece& PieceManager::SpawnBall(const std::string& typeId, glm::dvec3 pos){
    ManagedPiece p; p.state.id=nextId_++; p.typeId=typeId; p.spawn=pos;
    p.state.pos=pos; p.state.prevPos=pos; pieces_.push_back(p); return pieces_.back();
}
void PieceManager::RecoverOutOfBounds(const FieldManifest& m){
    for(auto&p:pieces_)
        if(p.state.pos.x<-2||p.state.pos.x>m.fieldLengthM+2||p.state.pos.y<-2||
           p.state.pos.y>m.fieldWidthM+2||p.state.pos.z<-1){
            p.state.pos=p.spawn; p.state.prevPos=p.spawn; p.state.active=true;
            if(onBodyReset) onBodyReset(p); }
}
}
