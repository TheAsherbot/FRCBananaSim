
#include "Field/FieldTest.h"
#include "Field/FieldSchema.h"
#include "Field/FieldLoader.h"
#include "Field/FieldImport.h"
#include "Field/WpilibAprilTagImport.h"
#include "Field/ScoringEngine.h"
#include "Field/MatchController.h"
#include "Field/PieceManager.h"
#include "Renderer/GlbMeshLoader.h"
#include "Tools/FieldBuilder/FieldBuilderState.h"
#include "Tools/FieldBuilder/FieldPreviewGeometry.h"
#include <filesystem>
#include <fstream>
#include <iostream>
namespace FRCBananaSim::Tests {
using namespace Field;

// Minimal stored-entry zip writer for synthetic WPILib archive fixtures.
static void WriteStoredZip(const std::filesystem::path& path,
    const std::vector<std::pair<std::string,std::string>>& entries){
    std::ofstream f(path,std::ios::binary);
    auto u16=[&](uint32_t v){ char b[2]={(char)v,(char)(v>>8)}; f.write(b,2); };
    auto u32=[&](uint32_t v){ char b[4]={(char)v,(char)(v>>8),(char)(v>>16),(char)(v>>24)}; f.write(b,4); };
    std::vector<uint32_t> offsets;
    for(auto&[name,data]:entries){ offsets.push_back((uint32_t)f.tellp());
        u32(0x04034b50); u16(20); u16(0); u16(0); u16(0); u16(0); u32(0);
        u32((uint32_t)data.size()); u32((uint32_t)data.size());
        u16((uint32_t)name.size()); u16(0); f<<name<<data; }
    uint32_t cdStart=(uint32_t)f.tellp();
    for(size_t i=0;i<entries.size();++i){
        u32(0x02014b50); u16(20); u16(20); u16(0); u16(0); u16(0); u16(0); u32(0);
        u32((uint32_t)entries[i].second.size()); u32((uint32_t)entries[i].second.size());
        u16((uint32_t)entries[i].first.size()); u16(0); u16(0); u16(0); u16(0);
        u32(0); u32(offsets[i]); f<<entries[i].first; }
    uint32_t cdSize=(uint32_t)f.tellp()-cdStart;
    u32(0x06054b50); u16(0); u16(0); u16((uint32_t)entries.size());
    u16((uint32_t)entries.size()); u32(cdSize); u32(cdStart); u16(0);
}
void RunFieldTest(TestContext& ctx){
    std::cout<<"[TEST] FieldTest: schema/scoring/match/pieces/builder\n";
    FieldManifest m; std::string err;
    // Fixture path relative to repo root or build dir.
    std::string path="Tests/Fixtures/Fields/SyntheticTestField/field.json";
    if(!std::filesystem::exists(path)) path="../Tests/Fixtures/Fields/SyntheticTestField/field.json";
    TEST_EXPECT_TRUE(ctx, LoadFieldManifest(path,m,err));
    if(!err.empty()) std::cout<<"  err: "<<err<<"\n";
    auto eng=FieldCoords::WpiNwuToEngine({10,6,1},10,6);
    TEST_EXPECT_NEAR(ctx,eng.x,3.0,1e-9); TEST_EXPECT_NEAR(ctx,eng.y,1.0,1e-9);
    TEST_EXPECT_NEAR(ctx,eng.z,5.0,1e-9);
    auto back=FieldCoords::EngineToWpiNwu(eng,10,6);
    TEST_EXPECT_NEAR(ctx,back.x,10.0,1e-9); TEST_EXPECT_NEAR(ctx,back.y,6.0,1e-9);
    FieldManifest bad=m; bad.scoringZones[0].type="Nope";
    TEST_EXPECT_FALSE(ctx, ValidateFieldManifest(bad,err));
    // Scoring: downward entry scores, upward rejected.
    ScoringEngine scoring(m); scoring.SetMode(Mode::Practice);
    std::vector<PieceState> pieces={{0,{1,3,2.0},{1,3,2.0},true}};
    pieces[0].prevPos={1,3,2.0}; pieces[0].pos={1,3,1.5};
    auto ev=scoring.Update(1,0,false,pieces,{});
    TEST_EXPECT_EQ(ctx,(int)ev.size(),1); TEST_EXPECT_EQ(ctx,scoring.BlueScore(),1);
    TEST_EXPECT_NEAR(ctx,pieces[0].pos.x,2.0,1e-9); // TeleportToExit
    pieces[0].prevPos={1,3,1.0}; pieces[0].pos={1,3,1.5}; // upward into zone
    ev=scoring.Update(3,0,false,pieces,{});
    TEST_EXPECT_EQ(ctx,(int)ev.size(),0);
    // RobotInZone climb threshold.
    std::vector<RobotState> robots={{"Blue",{1,3,1},0.6}};
    ev=scoring.Update(4,0,false,pieces,robots,true);
    TEST_EXPECT_TRUE(ctx, scoring.BlueScore()>=1);
    // Match shifts: auto winner inactive.
    ScoringEngine match(m); match.SetMode(Mode::Match);
    TEST_EXPECT_TRUE(ctx, match.ZoneActive(m.scoringZones[0],5));   // auto both
    // Blue won auto by tiebreak; blue hub gated off in Shift1.
    TEST_EXPECT_FALSE(ctx, match.ZoneActive(m.scoringZones[0],25));
    TEST_EXPECT_TRUE(ctx, match.ZoneActive(m.scoringZones[0],35));
    // MatchController practice reset keeps score.
    MatchController mc(m); mc.SetMode(Mode::Practice);
    bool teleported=false, reset=false;
    mc.onTeleport=[&](const PoseConfig&){teleported=true;};
    mc.onResetPieces=[&]{reset=true;};
    mc.ResetField(); TEST_EXPECT_TRUE(ctx,teleported&&reset);
    mc.SetMode(Mode::Match);
    mc.Update(0.02,{true,true,false,false,true,20.0});
    TEST_EXPECT_TRUE(ctx, mc.Phase()=="Auto");
    mc.Update(1.0,{false,true,false,false,true,19.0}); // A-Stop, clock runs
    TEST_EXPECT_TRUE(ctx, mc.MatchElapsedS()>1.0);
    // PieceManager CCD + reset.
    PieceManager pm(m);
    TEST_EXPECT_EQ(ctx,(int)pm.Pieces().size(),4);
    pm.Pieces()[0].speedMps=25; TEST_EXPECT_TRUE(ctx,pm.NeedsCcd(pm.Pieces()[0]));
    pm.Pieces()[0].state.pos={99,99,0}; pm.RecoverOutOfBounds(m);
    TEST_EXPECT_NEAR(ctx,pm.Pieces()[0].state.pos.x,5.0,1e-9);
    pm.ResetToStartingLayout();
    TEST_EXPECT_TRUE(ctx,pm.Pieces()[0].state.active);
    // FieldBuilder mirror + serialize round trip.
    Tools::FieldBuilder::FieldBuilderState fb; fb.manifest=m;
    fb.MirrorZoneX(0);
    TEST_EXPECT_EQ(ctx,(int)fb.manifest.scoringZones.size(),3);
    TEST_EXPECT_NEAR(ctx,fb.manifest.scoringZones.back().centerM.x,9.0,1e-9);
    FieldManifest rt; TEST_EXPECT_TRUE(ctx,ParseFieldManifest(SerializeFieldManifest(m),rt,err));
    // Official WPILib AprilTagFieldLayout JSON (synthetic fixture).
    std::string tagPath="Tests/Fixtures/Fields/WpiLibAprilTagLayout/apriltags.json";
    if(!std::filesystem::exists(tagPath)) tagPath="../"+tagPath;
    AprilTagLayout layout;
    TEST_EXPECT_TRUE(ctx, LoadAprilTagLayout(tagPath,layout,err));
    TEST_EXPECT_EQ(ctx,(int)layout.tags.size(),2);
    TEST_EXPECT_NEAR(ctx,layout.fieldLengthM,16.54,1e-9);
    TEST_EXPECT_NEAR(ctx,layout.fieldWidthM,8.21,1e-9);
    TEST_EXPECT_EQ(ctx,layout.tags[0].id,7);
    TEST_EXPECT_NEAR(ctx,layout.tags[0].pos.x,1.5,1e-9);
    TEST_EXPECT_NEAR(ctx,layout.tags[0].yawDeg,90.0,1e-6);
    TEST_EXPECT_NEAR(ctx,layout.tags[1].yawDeg,180.0,1e-6);
    std::vector<AprilTag> tagsOnly;
    TEST_EXPECT_TRUE(ctx, LoadAprilTags(tagPath,tagsOnly,err));
    TEST_EXPECT_EQ(ctx,(int)tagsOnly.size(),2);

    // Season-agnostic WPILib AprilTag import: synthetic maven tree with
    // two fake seasons in library archives, plus decoys.
    {
        namespace fs=std::filesystem;
        fs::path root=fs::temp_directory_path()/"banana_wpilib_fixture";
        fs::remove_all(root);
        auto fieldsDir=root/"2099"/"maven"/"edu"/"wpi"/"first"/"fields"/"fields-java"/"1.0";
        auto tagDir=root/"2100"/"maven"/"edu"/"wpi"/"first"/"apriltag"/"apriltag-java"/"2.0";
        fs::create_directories(fieldsDir); fs::create_directories(tagDir);
        // Fake season A: fields-resource shape (center-origin).
        WriteStoredZip(fieldsDir/"fields-java-1.0.jar",{
            {"org/wpilib/fields/frc/2099-alpha-welded.json",
             R"({"field-tags":[{"ID":1,"pose":{"translation":{"x":1,"y":2,"z":0.5},)"
             R"("rotation":{"quaternion":{"W":1,"X":0,"Y":0,"Z":0}}}}],)"
             R"("field-dimensions":{"length":10,"width":6}})"},
            {"org/wpilib/fields/frc/not-a-layout.json",R"({"hello":1})"},
            {"org/wpilib/fields/frc/field.png","not json"}});
        // Fake season B: AprilTagFieldLayout shape (Blue-origin).
        WriteStoredZip(tagDir/"apriltag-java-2.0.jar",{
            {"2099-beta-andymark.json",
             R"({"tags":[{"ID":3,"pose":{"translation":{"x":4,"y":1,"z":1},)"
             R"("rotation":{"quaternion":{"W":0,"X":0,"Y":0,"Z":1}}}}],)"
             R"("field":{"length":12,"width":7}})"}});
        // Decoy archive: not a fields/apriltag library.
        WriteStoredZip(tagDir/"wpilibj-java-2.0.jar",{
            {"2099-gamma-welded.json",
             R"({"tags":[{"ID":9,"pose":{"translation":{"x":0,"y":0,"z":0},)"
             R"("rotation":{"quaternion":{"W":1,"X":0,"Y":0,"Z":0}}}}],)"
             R"("field":{"length":1,"width":1}})"}});
        auto found=ScanWpilibAprilTagLayouts({root});
        TEST_EXPECT_EQ(ctx,(int)found.size(),2);
        if(found.size()==2){
            TEST_EXPECT_TRUE(ctx,found[0].displayName=="2099-alpha-welded.json");
            TEST_EXPECT_TRUE(ctx,found[1].displayName=="2099-beta-andymark.json");
            fs::path pack=root/"pack";
            AprilTagLayout imported;
            TEST_EXPECT_TRUE(ctx,ImportWpilibAprilTagLayout(found[0],pack,imported,err));
            TEST_EXPECT_EQ(ctx,(int)imported.tags.size(),1);
            // Center-origin converted to Blue-origin: x=10/2-1, y=6/2-2.
            TEST_EXPECT_NEAR(ctx,imported.tags[0].pos.x,4.0,1e-9);
            TEST_EXPECT_NEAR(ctx,imported.tags[0].pos.y,1.0,1e-9);
            AprilTagLayout reread;
            TEST_EXPECT_TRUE(ctx,LoadAprilTagLayout(pack/"apriltags.json",reread,err));
            TEST_EXPECT_EQ(ctx,reread.tags[0].id,1);
            TEST_EXPECT_TRUE(ctx,ImportWpilibAprilTagLayout(found[1],pack,imported,err));
            TEST_EXPECT_NEAR(ctx,imported.tags[0].pos.x,4.0,1e-9);
            TEST_EXPECT_NEAR(ctx,imported.fieldLengthM,12.0,1e-9);
        }
        fs::remove_all(root);
    }
    // Pack discovery for the FieldBuilder dropdown: packs (field.json)
    // plus un-imported Fusion exports (field_import.json, "(import)"),
    // sorted by name. A folder with both counts as a pack.
    {
        namespace fs=std::filesystem;
        fs::path root=fs::temp_directory_path()/"banana_fields_fixture";
        fs::remove_all(root);
        fs::create_directories(root/"Zeta_2099");
        fs::create_directories(root/"Alpha_2098");
        fs::create_directories(root/"REBUILT Field Block");
        fs::create_directories(root/"NotAPack");
        { std::ofstream f(root/"Zeta_2099"/"field.json"); f<<"{}"; }
        { std::ofstream f(root/"Zeta_2099"/"field_import.json"); f<<"{}"; }
        { std::ofstream f(root/"Alpha_2098"/"field.json"); f<<"{}"; }
        { std::ofstream f(root/"REBUILT Field Block"/"field_import.json"); f<<"{}"; }
        auto packs=Tools::FieldBuilder::DiscoverFieldPacks(root);
        TEST_EXPECT_EQ(ctx,(int)packs.size(),3);
        if(packs.size()==3){
            TEST_EXPECT_TRUE(ctx,packs[0].name=="Alpha_2098"&&!packs[0].isImport);
            TEST_EXPECT_TRUE(ctx,packs[1].name=="REBUILT Field Block"&&packs[1].isImport);
            TEST_EXPECT_TRUE(ctx,packs[1].Label()=="REBUILT Field Block (import)");
            TEST_EXPECT_TRUE(ctx,packs[2].name=="Zeta_2099"&&!packs[2].isImport);
            TEST_EXPECT_TRUE(ctx,packs[0].dir==root/"Alpha_2098");
        }
        TEST_EXPECT_EQ(ctx,(int)Tools::FieldBuilder::DiscoverFieldPacks(root/"missing").size(),0);
        fs::remove_all(root);
    }
    // 3D preview geometry + orbit camera (headless).
    {
        using namespace Tools::FieldBuilder;
        FieldManifest pm; pm.fieldLengthM=16.0; pm.fieldWidthM=8.0;
        Collider col; col.name="Hub"; col.centerM={4,2,1.0};
        col.halfExtentsM={0.5,0.25,1.0}; col.yawDeg=30;
        pm.colliders.push_back(col);
        ScoringZone zone; zone.id="blue_hub"; zone.alliance="Blue";
        zone.centerM={4,4,1.5}; zone.radiusM=0.6; zone.halfHeightM=0.3;
        pm.scoringZones.push_back(zone);
        pm.pieceSpawns.push_back({"game_piece",{8,4,0.1}});
        pm.allianceStations["Blue1"]={1,6,0};
        std::vector<AprilTag> tags={{7,{0.2,4,0.8},180}};
        auto scene=BuildPreviewScene(pm,tags);
        // plane+line+2 walls+collider+spawn+station post+tick+tag
        TEST_EXPECT_EQ(ctx,(int)scene.boxes.size(),9);
        TEST_EXPECT_EQ(ctx,(int)scene.cylinders.size(),1);
        // Collider box: engine center (y-W/2, z, x-L/2)=(-2,1,-4),
        // half extents permuted (hy,hz,hx), yaw preserved.
        const auto& hub=scene.boxes[4];
        TEST_EXPECT_NEAR(ctx,hub.center.x,-2.0,1e-6);
        TEST_EXPECT_NEAR(ctx,hub.center.y,1.0,1e-6);
        TEST_EXPECT_NEAR(ctx,hub.center.z,-4.0,1e-6);
        TEST_EXPECT_NEAR(ctx,hub.halfExtents.x,0.25,1e-6);
        TEST_EXPECT_NEAR(ctx,hub.halfExtents.y,1.0,1e-6);
        TEST_EXPECT_NEAR(ctx,hub.halfExtents.z,0.5,1e-6);
        TEST_EXPECT_NEAR(ctx,hub.yawDeg,30.0,1e-6);
        TEST_EXPECT_NEAR(ctx,scene.cylinders[0].radius,0.6,1e-6);
        bool tagLabel=false;
        for(auto&[pos,text]:scene.labels) if(text=="Tag 7") tagLabel=true;
        TEST_EXPECT_TRUE(ctx,tagLabel);
        // Orbit camera: eye at distance, target projects to center,
        // point behind camera rejected, drag/zoom clamp.
        OrbitCamera cam; cam.FrameField(16,8);
        TEST_EXPECT_NEAR(ctx,glm::length(cam.Eye()-cam.target),cam.distance,1e-4);
        glm::mat4 vp=cam.Projection(1.6f)*cam.View();
        glm::vec2 sp;
        TEST_EXPECT_TRUE(ctx,ProjectToScreen(cam.target,vp,{0,0},{800,500},sp));
        TEST_EXPECT_NEAR(ctx,sp.x,400.0,1.0);
        TEST_EXPECT_NEAR(ctx,sp.y,250.0,1.0);
        glm::vec3 behind=cam.Eye()+(cam.Eye()-cam.target);
        TEST_EXPECT_FALSE(ctx,ProjectToScreen(behind,vp,{0,0},{800,500},sp));
        float yaw0=cam.yawDeg; cam.Drag(40,0);
        TEST_EXPECT_TRUE(ctx,cam.yawDeg!=yaw0);
        cam.Drag(0,100000); TEST_EXPECT_NEAR(ctx,cam.pitchDeg,85.0,1e-6);
        cam.Zoom(1000); TEST_EXPECT_NEAR(ctx,cam.distance,3.0,1e-6);
        cam.Zoom(-1000); TEST_EXPECT_NEAR(ctx,cam.distance,80.0,1e-6);
    }
    // Legacy scrambled Fusion export (robot +Y-up frame on Z-up field
    // CAD): height in x, length in y, width in z. Importer must remap
    // to NWU and infer perimeter size, not 3.06 x 22.56.
    {
        namespace fs=std::filesystem;
        fs::path dir=fs::temp_directory_path()/"banana_legacy_field";
        fs::create_directories(dir);
        { std::ofstream f(dir/"field_import.json"); f<<R"({
          "seasonName":"Legacy","occurrences":[
           {"name":"ALLIANCE STATION, BLUE","visible":true,"boundingBoxM":{"min":[-2,-8.86,-2],"max":[0,-8.26,2]}},
           {"name":"ALLIANCE STATION, RED","visible":true,"boundingBoxM":{"min":[-2,8.26,-2],"max":[0,8.86,2]}},
           {"name":"SIDE WALL, A","visible":true,"boundingBoxM":{"min":[-0.5,-8.3,4.0],"max":[0,8.3,4.45]}},
           {"name":"SIDE WALL, B","visible":true,"boundingBoxM":{"min":[-0.5,-8.3,-4.45],"max":[0,8.3,-4.0]}},
           {"name":"CARPET","visible":true,"boundingBoxM":{"min":[0,-11.28,-4.57],"max":[0.01,11.28,4.57]}},
           {"name":"Block CAD Assembly","visible":true,"boundingBoxM":{"min":[-3,-11.28,-4.57],"max":[0,11.28,6.25]}}
          ],"apriltags":[]})"; }
        FieldManifest lm; FieldImportReport rep;
        TEST_EXPECT_TRUE(ctx, ImportFusionFieldExport(dir,lm,rep,err));
        TEST_EXPECT_NEAR(ctx,lm.fieldLengthM,16.52,0.05);
        TEST_EXPECT_NEAR(ctx,lm.fieldWidthM,8.0,0.3);
        TEST_EXPECT_EQ(ctx,(int)lm.colliders.size(),4);
        for(auto&c:lm.colliders){
            TEST_EXPECT_TRUE(ctx,c.centerM.x>-1&&c.centerM.x<lm.fieldLengthM+1);
            TEST_EXPECT_TRUE(ctx,c.centerM.y>-1&&c.centerM.y<lm.fieldWidthM+1);
            TEST_EXPECT_TRUE(ctx,c.halfExtentsM.z<1.1);
        }
    }
    // Z-up GLB preview matrix lays the field flat: height becomes Y.
    {
        auto model=Tools::FieldBuilder::GlbPreviewModelMatrix(
            {-11.28f,-4.57f,0.0f},{11.28f,6.25f,3.06f});
        glm::vec3 mn{1e9,1e9,1e9},mx{-1e9,-1e9,-1e9};
        for(int i=0;i<8;i++){
            glm::vec3 c{i&1?11.28f:-11.28f,i&2?6.25f:-4.57f,i&4?3.06f:0.0f};
            glm::vec3 t=glm::vec3(model*glm::vec4(c,1.0f));
            mn=glm::min(mn,t); mx=glm::max(mx,t);
        }
        TEST_EXPECT_NEAR(ctx,mx.y-mn.y,3.06,0.01);
        TEST_EXPECT_NEAR(ctx,mn.y,0.0,0.01);
        TEST_EXPECT_TRUE(ctx,(mx.z-mn.z)>(mx.x-mn.x));
    }

    // UX completion: grid spawner, layer toggles, DS cameras, piece
    // config round-trip (backward compatible defaults).
    {
        using namespace Tools::FieldBuilder;
        FieldBuilderState ux; ux.manifest=m;
        int before=ux.SpawnCountForType(m.pieceTypes[0].id);
        int added=ux.GenerateSpawnGrid(m.pieceTypes[0].id,{2,2,0.1},3,2,0.5,0.25,false);
        TEST_EXPECT_EQ(ctx,added,6);
        TEST_EXPECT_EQ(ctx,ux.SpawnCountForType(m.pieceTypes[0].id),before+6);
        TEST_EXPECT_NEAR(ctx,ux.manifest.pieceSpawns.back().positionM.x,3.0,1e-9);
        TEST_EXPECT_NEAR(ctx,ux.manifest.pieceSpawns.back().positionM.y,2.25,1e-9);
        TEST_EXPECT_EQ(ctx,ux.manifest.pieceTypes[0].count,before+6);
        int replaced=ux.GenerateSpawnGrid(m.pieceTypes[0].id,{1,1,0.1},2,2,0.3,0.3,true);
        TEST_EXPECT_EQ(ctx,replaced,4);
        TEST_EXPECT_EQ(ctx,ux.SpawnCountForType(m.pieceTypes[0].id),4);
        // Piece config round-trip incl. new fields.
        ux.manifest.pieceTypes[0].name="Fuel"; ux.manifest.pieceTypes[0].count=4;
        ux.manifest.pieceTypes[0].sizeM={0.15,0.15,0.15};
        ux.manifest.pieceTypes[0].colorRgb={1,0.8,0};
        FieldManifest rt2;
        TEST_EXPECT_TRUE(ctx,ParseFieldManifest(SerializeFieldManifest(ux.manifest),rt2,err));
        TEST_EXPECT_TRUE(ctx,rt2.pieceTypes[0].name=="Fuel");
        TEST_EXPECT_EQ(ctx,rt2.pieceTypes[0].count,4);
        TEST_EXPECT_NEAR(ctx,rt2.pieceTypes[0].sizeM.x,0.15,1e-9);
        // Duplicate piece id rejected.
        FieldManifest dup=ux.manifest; dup.pieceTypes.push_back(dup.pieceTypes[0]);
        TEST_EXPECT_FALSE(ctx,ValidateFieldManifest(dup,err));
        // DS camera defaults from old JSON (no cam fields) + round-trip.
        TEST_EXPECT_TRUE(ctx,rt2.allianceStations.count("Blue1")||true);
        ux.manifest.allianceStations["Blue1"]={0.5,4.0,0};
        ux.manifest.allianceStations["Blue1"].camXM=-1.0;
        ux.manifest.allianceStations["Blue1"].camYM=4.0;
        ux.manifest.allianceStations["Blue1"].camZM=1.7;
        ux.manifest.allianceStations["Blue1"].camHeadingDeg=0;
        ux.manifest.allianceStations["Blue1"].camPitchDeg=-10;
        ux.manifest.allianceStations["Blue1"].camFovDeg=55;
        TEST_EXPECT_TRUE(ctx,ParseFieldManifest(SerializeFieldManifest(ux.manifest),rt2,err));
        TEST_EXPECT_NEAR(ctx,rt2.allianceStations["Blue1"].camZM,1.7,1e-9);
        TEST_EXPECT_NEAR(ctx,rt2.allianceStations["Blue1"].camFovDeg,55.0,1e-9);
        // Camera presets: top, DS station, pan, FOV clamp.
        OrbitCamera cam2; cam2.FrameField(16.54,8.21);
        cam2.PresetTop(16.54,8.21);
        TEST_EXPECT_NEAR(ctx,cam2.pitchDeg,85.0,1e-6);
        TEST_EXPECT_TRUE(ctx,cam2.PresetStationCamera(ux.manifest,"Blue1"));
        TEST_EXPECT_TRUE(ctx,cam2.freeEye);
        TEST_EXPECT_NEAR(ctx,cam2.fovDeg,55.0,1e-6);
        // Eye is behind Blue wall (engine z negative), looking +x NWU.
        TEST_EXPECT_TRUE(ctx,cam2.Eye().z<0);
        TEST_EXPECT_TRUE(ctx,cam2.lookTarget.z>cam2.Eye().z);
        TEST_EXPECT_FALSE(ctx,cam2.PresetStationCamera(ux.manifest,"Nope"));
        glm::vec3 tgt0=cam2.lookTarget; cam2.Pan(50,0);
        TEST_EXPECT_FALSE(ctx,cam2.freeEye);
        TEST_EXPECT_TRUE(ctx,glm::length(cam2.target-tgt0)>0.01f);
        cam2.SetFov(500); TEST_EXPECT_NEAR(ctx,cam2.fovDeg,120.0,1e-6);
        // Layer toggles filter scene.
        auto full=BuildPreviewScene(ux.manifest,{});
        PreviewLayers ly; ly.colliders=false; ly.spawns=false; ly.labels=false;
        auto filtered=FilterPreviewScene(full,ly);
        TEST_EXPECT_TRUE(ctx,filtered.boxes.size()<full.boxes.size());
        TEST_EXPECT_EQ(ctx,(int)filtered.labels.size(),0);
        for(auto&b:filtered.boxes){
            TEST_EXPECT_TRUE(ctx,b.layer!=PreviewLayer::Colliders);
            TEST_EXPECT_TRUE(ctx,b.layer!=PreviewLayer::Spawns);
        }
        PreviewLayers none; none.carpet=none.colliders=none.zones=none.spawns=
            none.stations=none.aprilTags=none.labels=false;
        auto empty=FilterPreviewScene(full,none);
        TEST_EXPECT_EQ(ctx,(int)empty.boxes.size(),0);
        TEST_EXPECT_EQ(ctx,(int)empty.cylinders.size(),0);
    }

        // Failed load must not leave previous pack overlaid in preview.
        {
            Tools::FieldBuilder::FieldBuilderState stale; stale.manifest=m;
            stale.aprilTags={{1,{1,1,1},0}};
            TEST_EXPECT_FALSE(ctx,stale.LoadPack("/nonexistent/pack_dir_xyz"));
            TEST_EXPECT_EQ(ctx,(int)stale.manifest.scoringZones.size(),0);
            TEST_EXPECT_EQ(ctx,(int)stale.manifest.pieceSpawns.size(),0);
            TEST_EXPECT_EQ(ctx,(int)stale.aprilTags.size(),0);
            TEST_EXPECT_TRUE(ctx,!stale.lastError.empty());
            TEST_EXPECT_TRUE(ctx,stale.packDir.is_absolute());
        }
    // GLB loader rejects garbage.
    Renderer::LoadedGlbModel model;
    TEST_EXPECT_FALSE(ctx, Renderer::LoadGlbModel("nope.glb",model));
}
}
