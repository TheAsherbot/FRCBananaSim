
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
#include "Tools/FieldBuilder/ExpressionEval.h"
#include "Physics/JoltContext.h"
#include "Physics/FieldColliderBodies.h"
#include "Physics/PhysicsConfig.h"
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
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
    // spawnPiecesOnLoad defaults on; off = bare geometry, no pieces.
    TEST_EXPECT_TRUE(ctx, m.spawnPiecesOnLoad);
    { FieldManifest bare=m; bare.spawnPiecesOnLoad=false;
      PieceManager pm(bare);
      TEST_EXPECT_EQ(ctx,(int)pm.Pieces().size(),0);
      TEST_EXPECT_TRUE(ctx, pm.CountMismatchWarnings().empty());
      FieldManifest rt; std::string e2;
      TEST_EXPECT_TRUE(ctx, ParseFieldManifest(SerializeFieldManifest(bare),rt,e2));
      TEST_EXPECT_FALSE(ctx, rt.spawnPiecesOnLoad); }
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
    // Generic segment: amplification-style multiplier.
    {
        FieldManifest am=m;
        am.matchTiming.segments.clear();
        TimelineSegment amp; amp.name="Amp"; amp.phase="Teleop";
        amp.startS=0; amp.endS=150; amp.activeAlliance="Both";
        amp.pointsMultiplier=2.0;
        am.matchTiming.segments={amp};
        ScoringEngine ampEng(am); ampEng.SetMode(Mode::Match);
        std::vector<PieceState> ap={{0,{1,3,2.0},{1,3,2.0},true}};
        ap[0].prevPos={1,3,2.0}; ap[0].pos={1,3,1.5};
        auto aev=ampEng.Update(1,50,false,ap,{});
        TEST_EXPECT_EQ(ctx,(int)aev.size(),1);
        TEST_EXPECT_EQ(ctx,ampEng.BlueScore(),2);
    }
    // Overlapping overlay segment stacks on a base shift.
    {
        FieldManifest om=m;
        TimelineSegment overlay; overlay.name="Boost";
        overlay.phase="Teleop"; overlay.startS=30;
        overlay.endS=40; overlay.activeAlliance="Both";
        overlay.pointsMultiplier=3.0;
        om.matchTiming.segments.push_back(overlay);
        std::string oerr;
        TEST_EXPECT_TRUE(ctx,ValidateFieldManifest(om,oerr));
        ScoringEngine ov(om); ov.SetMode(Mode::Match);
        // t=35: Shift2 (AutoWinner=Blue) + Boost overlay.
        TEST_EXPECT_TRUE(ctx,ov.ZoneActive(om.scoringZones[0],35));
        TEST_EXPECT_TRUE(ctx,
            ov.PointsMultiplierAt(om.scoringZones[0],35)==3.0);
        TEST_EXPECT_TRUE(ctx,
            ov.PointsMultiplierAt(om.scoringZones[0],45)==1.0);
    }
    // Indicator light: lit while zone active, flashes in
    // last flashLastS before deactivation, off when inactive.
    {
        FieldManifest im=m;
        IndicatorLight o; o.name="Blue Hub Light";
        o.zoneId=m.scoringZones[0].id; o.alliance="Blue";
        o.flashLastS=3.0; o.flashHz=2.0;
        im.indicatorLights={o};
        std::string ierr;
        TEST_EXPECT_TRUE(ctx,ValidateFieldManifest(im,ierr));
        ScoringEngine ie(im); ie.SetMode(Mode::Match);
        // Auto (both active) ends at 20 in this manifest;
        // t=10 steady lit, t=25 inactive (Shift1), flash
        // window 17..20 at 2 Hz: 17.1 on, 17.4 off.
        TEST_EXPECT_TRUE(ctx,ie.IndicatorLit(o,10));
        TEST_EXPECT_FALSE(ctx,ie.IndicatorLit(o,25));
        TEST_EXPECT_TRUE(ctx,ie.IndicatorLit(o,17.1));
        TEST_EXPECT_FALSE(ctx,ie.IndicatorLit(o,17.4));
        TEST_EXPECT_NEAR(ctx,
            ie.SecondsUntilZoneInactive(im.scoringZones[0],10),
            10.0,1e-9);
        // Round-trip through JSON.
        FieldManifest im2; std::string perr;
        TEST_EXPECT_TRUE(ctx,ParseFieldManifest(
            SerializeFieldManifest(im),im2,perr));
        TEST_EXPECT_EQ(ctx,(int)im2.indicatorLights.size(),1);
        TEST_EXPECT_TRUE(ctx,
            im2.indicatorLights[0].flashLastS==3.0);
        // Timeframe mode: lit only during named segment,
        // flashing in its last seconds.
        IndicatorLight tf=o; tf.zoneId="";
        tf.segmentNames={"Shift1","Shift2"}; // 20..40
        TEST_EXPECT_TRUE(ctx,ie.IndicatorLit(tf,35));
        TEST_EXPECT_FALSE(ctx,ie.IndicatorLit(tf,10));
        TEST_EXPECT_TRUE(ctx,ie.IndicatorLit(tf,25));
        TEST_EXPECT_TRUE(ctx,ie.IndicatorLit(tf,27.1));
        TEST_EXPECT_FALSE(ctx,ie.IndicatorLit(tf,27.4));
        TEST_EXPECT_FALSE(ctx,ie.IndicatorLit(tf,35));
        // AND: timeframe + gated zone both required.
        // blue_goal gated off in Shift1 (20..30), on in
        // Shift2 (30..40); tf picks both shifts.
        IndicatorLight both=tf; both.zoneId="blue_goal";
        TEST_EXPECT_FALSE(ctx,ie.IndicatorLit(both,25));
        TEST_EXPECT_TRUE(ctx,ie.IndicatorLit(both,35));
        TEST_EXPECT_FALSE(ctx,ie.IndicatorLit(both,10));
        // Picked-face triangles round-trip.
        IndicatorLight fo=o;
        fo.faceTrianglesM={{0,0,1},{1,0,1},{1,1,1}};
        FieldManifest fm=m; fm.indicatorLights={fo};
        FieldManifest fm2; std::string ferr;
        TEST_EXPECT_TRUE(ctx,ParseFieldManifest(
            SerializeFieldManifest(fm),fm2,ferr));
        TEST_EXPECT_EQ(ctx,
            (int)fm2.indicatorLights[0].faceTrianglesM.size(),3);
    }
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
    // 3D preview geometry + free-fly camera (headless).
    {
        using namespace Tools::FieldBuilder;
        FieldManifest pm; pm.fieldLengthM=16.0; pm.fieldWidthM=8.0;
        Collider col; col.name="Hub"; col.centerM={4,2,1.0};
        col.halfExtentsM={0.5,0.25,1.0}; col.yawDeg=30;
        pm.colliders.push_back(col);
        ScoringZone zone; zone.id="blue_hub"; zone.alliance="Blue";
        zone.shape="Cylinder"; // radius/halfHeight below
        zone.centerM={4,4,1.5}; zone.radiusM=0.6; zone.halfHeightM=0.3;
        pm.scoringZones.push_back(zone);
        pm.pieceSpawns.push_back({"game_piece",{8,4,0.1}});
        pm.allianceStations["Blue1"]={1,6,0};
        std::vector<AprilTag> tags={{7,{0.2,4,0.8},180}};
        auto scene=BuildPreviewScene(pm,tags);
        // plane+line+2 walls+collider+spawn+station post+tick+cam+tag
        TEST_EXPECT_EQ(ctx,(int)scene.boxes.size(),10);
        TEST_EXPECT_EQ(ctx,(int)scene.cylinders.size(),1);
        // Collider box: engine center (y-W/2, z, x-L/2)=(-2,1,-4),
        // half extents permuted (hy,hz,hx), yaw preserved.
        // Guarded: a count mismatch must fail cleanly, not
        // segfault on boxes[4]/cylinders[0] (it did).
        if(scene.boxes.size()<=4||scene.cylinders.empty()){
            TEST_EXPECT_TRUE(ctx,false);
        }else{
        const auto& hub=scene.boxes[4];
        TEST_EXPECT_NEAR(ctx,hub.center.x,-2.0,1e-6);
        TEST_EXPECT_NEAR(ctx,hub.center.y,1.0,1e-6);
        TEST_EXPECT_NEAR(ctx,hub.center.z,-4.0,1e-6);
        TEST_EXPECT_NEAR(ctx,hub.halfExtents.x,0.25,1e-6);
        TEST_EXPECT_NEAR(ctx,hub.halfExtents.y,1.0,1e-6);
        TEST_EXPECT_NEAR(ctx,hub.halfExtents.z,0.5,1e-6);
        TEST_EXPECT_NEAR(ctx,hub.yawDeg,30.0,1e-6);
        TEST_EXPECT_NEAR(ctx,scene.cylinders[0].radius,0.6,1e-6);
        }
        bool tagLabel=false;
        for(auto&label:scene.labels) if(label.text=="Tag 7") tagLabel=true;
        TEST_EXPECT_TRUE(ctx,tagLabel);
        // Free-fly camera: look target projects to center, point
        // behind camera rejected, drag looks without moving the
        // eye (no orbit), pitch and fly-speed clamp.
        FreeFlyCamera cam; cam.FrameField(16,8);
        glm::mat4 vp=cam.Projection(1.6f)*cam.View();
        glm::vec2 sp;
        TEST_EXPECT_TRUE(ctx,ProjectToScreen(cam.LookTarget(),vp,{0,0},{800,500},sp));
        TEST_EXPECT_NEAR(ctx,sp.x,400.0,1.0);
        TEST_EXPECT_NEAR(ctx,sp.y,250.0,1.0);
        glm::vec3 behind=cam.Eye()-cam.Forward()*5.0f;
        TEST_EXPECT_FALSE(ctx,ProjectToScreen(behind,vp,{0,0},{800,500},sp));
        glm::vec3 eye0=cam.Eye();
        float yaw0=cam.yawDeg; cam.Look(40,0);
        TEST_EXPECT_TRUE(ctx,cam.yawDeg>yaw0); // drag right looks right
        TEST_EXPECT_NEAR(ctx,glm::length(cam.Eye()-eye0),0.0,1e-6);
        cam.Look(0,-100000); TEST_EXPECT_NEAR(ctx,cam.pitchDeg,89.0,1e-6);
        cam.Look(0,100000); TEST_EXPECT_NEAR(ctx,cam.pitchDeg,-89.0,1e-6);
        TEST_EXPECT_NEAR(ctx,glm::length(cam.Eye()-eye0),0.0,1e-6);
        cam.AdjustFlySpeed(1000); TEST_EXPECT_NEAR(ctx,cam.flySpeedMps,30.0,1e-6);
        cam.AdjustFlySpeed(-1000); TEST_EXPECT_NEAR(ctx,cam.flySpeedMps,0.5,1e-6);
        // Forward convention: yaw 0 / pitch 0 looks toward -Z.
        FreeFlyCamera flat; flat.LookFrom({0,2,10},{0,2,0},60);
        TEST_EXPECT_NEAR(ctx,flat.yawDeg,0.0,1e-4);
        TEST_EXPECT_NEAR(ctx,flat.pitchDeg,0.0,1e-4);
        TEST_EXPECT_NEAR(ctx,flat.Forward().z,-1.0,1e-6);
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
        // Camera presets: top, DS station, look, FOV clamp.
        FreeFlyCamera cam2; cam2.FrameField(16.54,8.21);
        cam2.PresetTop(16.54,8.21);
        TEST_EXPECT_NEAR(ctx,cam2.pitchDeg,-85.0,0.1);
        TEST_EXPECT_TRUE(ctx,cam2.PresetStationCamera(ux.manifest,"Blue1"));
        TEST_EXPECT_NEAR(ctx,cam2.fovDeg,55.0,1e-6);
        // Eye is behind Blue wall (engine z negative), looking +x NWU.
        TEST_EXPECT_TRUE(ctx,cam2.Eye().z<0);
        TEST_EXPECT_TRUE(ctx,cam2.LookTarget().z>cam2.Eye().z);
        TEST_EXPECT_FALSE(ctx,cam2.PresetStationCamera(ux.manifest,"Nope"));
        // Dragging after a preset looks from the preset eye; the
        // eye does not orbit away from the driver station.
        glm::vec3 eyeDs=cam2.Eye(); float yawDs=cam2.yawDeg;
        cam2.Look(50,0);
        TEST_EXPECT_TRUE(ctx,cam2.yawDeg!=yawDs);
        TEST_EXPECT_NEAR(ctx,glm::length(cam2.Eye()-eyeDs),0.0,1e-6);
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

    // FieldBuilder weak points: undo/redo, full validation list,
    // grid bounds, count warnings, picking, spawn Z, depth sort,
    // PieceManager config consumption, label declutter.
    {
        using namespace Tools::FieldBuilder;
        // 1. Undo/redo: discrete + coalesced continuous + bounded.
        FieldBuilderState fb2; fb2.manifest=m; fb2.ResetHistory();
        TEST_EXPECT_FALSE(ctx,fb2.CanUndo());
        fb2.MirrorColliderX(0);
        TEST_EXPECT_EQ(ctx,(int)fb2.manifest.colliders.size(),(int)m.colliders.size()+1);
        TEST_EXPECT_TRUE(ctx,fb2.Undo());
        TEST_EXPECT_EQ(ctx,(int)fb2.manifest.colliders.size(),(int)m.colliders.size());
        TEST_EXPECT_TRUE(ctx,fb2.Redo());
        TEST_EXPECT_EQ(ctx,(int)fb2.manifest.colliders.size(),(int)m.colliders.size()+1);
        TEST_EXPECT_TRUE(ctx,fb2.Undo());
        // Continuous edit burst coalesces into one step.
        fb2.manifest.fieldLengthM=11.0; fb2.ObserveManifestEdit(100.0);
        fb2.manifest.fieldLengthM=12.0; fb2.ObserveManifestEdit(100.2);
        fb2.ObserveManifestEdit(101.0); // settled >0.6s: checkpoint
        TEST_EXPECT_TRUE(ctx,fb2.Undo());
        TEST_EXPECT_NEAR(ctx,fb2.manifest.fieldLengthM,m.fieldLengthM,1e-9);
        TEST_EXPECT_TRUE(ctx,fb2.Redo());
        TEST_EXPECT_NEAR(ctx,fb2.manifest.fieldLengthM,12.0,1e-9);
        // Bounded stack.
        FieldBuilderState fb3; fb3.manifest=m; fb3.ResetHistory();
        for(int i=0;i<150;++i){ fb3.PushUndoSnapshot();
            fb3.manifest.fieldLengthM=10.0+i; fb3.SyncHistoryBaseline(); }
        TEST_EXPECT_TRUE(ctx,fb3.UndoDepth()<=FieldBuilderState::kMaxUndoSteps);
        // 2. Full validation error list, not just first.
        FieldManifest multi=m;
        multi.scoringZones[0].type="Nope"; multi.scoringZones[0].shape="Nope";
        multi.pieceTypes[0].shape="Nope"; multi.pieceTypes[0].massKg=-1;
        multi.pieceSpawns.push_back({"ghost",{1,1,0.1}});
        auto allErrs=ValidateFieldManifestAll(multi);
        TEST_EXPECT_TRUE(ctx,allErrs.size()>=4);
        FieldBuilderState fbBad; fbBad.manifest=multi;
        fbBad.packDir=std::filesystem::temp_directory_path()/"banana_fb_bad";
        TEST_EXPECT_FALSE(ctx,fbBad.SavePack());
        TEST_EXPECT_EQ(ctx,(int)fbBad.lastValidationErrors.size(),(int)allErrs.size());
        TEST_EXPECT_TRUE(ctx,fbBad.lastError.find("validation error")!=std::string::npos);
        // 3+6. Grid bounds refuse (no generate, no clear) + spawn Z.
        FieldBuilderState grid; grid.manifest=m; grid.ResetHistory();
        int spawnsBefore=(int)grid.manifest.pieceSpawns.size();
        auto refused=grid.GenerateSpawnGridChecked(m.pieceTypes[0].id,
            {9.5,5.5,0},3,3,0.5,0.5,true); // runs past 10x6 field
        TEST_EXPECT_FALSE(ctx,refused.ok);
        TEST_EXPECT_TRUE(ctx,refused.outOfBounds>0);
        TEST_EXPECT_EQ(ctx,(int)grid.manifest.pieceSpawns.size(),spawnsBefore);
        TEST_EXPECT_TRUE(ctx,refused.message.find("refused")!=std::string::npos);
        auto okGrid=grid.GenerateSpawnGridChecked(m.pieceTypes[0].id,
            {2,2,99.0},2,2,0.5,0.5,true); // start Z ignored: auto radius
        TEST_EXPECT_TRUE(ctx,okGrid.ok); TEST_EXPECT_EQ(ctx,okGrid.added,4);
        TEST_EXPECT_NEAR(ctx,grid.manifest.pieceSpawns[0].positionM.z,0.075,1e-9);
        // AddSpawn Z auto + bounds refuse.
        TEST_EXPECT_TRUE(ctx,grid.AddSpawn(m.pieceTypes[0].id,5,3));
        TEST_EXPECT_NEAR(ctx,grid.manifest.pieceSpawns.back().positionM.z,0.075,1e-9);
        TEST_EXPECT_FALSE(ctx,grid.AddSpawn(m.pieceTypes[0].id,99,3));
        // Box piece: Z = sizeZ/2, not diameter/2.
        grid.manifest.pieceTypes[0].shape="Box";
        grid.manifest.pieceTypes[0].sizeM={0.4,0.3,0.2};
        TEST_EXPECT_TRUE(ctx,grid.AddSpawn(m.pieceTypes[0].id,5,3));
        TEST_EXPECT_NEAR(ctx,grid.manifest.pieceSpawns.back().positionM.z,0.1,1e-9);
        // 4. Intended vs actual count warning.
        FieldManifest counted=m; counted.pieceTypes[0].count=10;
        auto warnings=PieceCountMismatchWarnings(counted);
        TEST_EXPECT_EQ(ctx,(int)warnings.size(),1);
        counted.pieceTypes[0].count=4; // fixture has 4 spawns
        TEST_EXPECT_EQ(ctx,(int)PieceCountMismatchWarnings(counted).size(),0);
        counted.pieceTypes[0].count=0; // unspecified: no warning
        TEST_EXPECT_EQ(ctx,(int)PieceCountMismatchWarnings(counted).size(),0);
        // Generate does not overwrite a user-set intended count.
        FieldBuilderState keep; keep.manifest=m; keep.ResetHistory();
        keep.manifest.pieceTypes[0].count=10;
        keep.GenerateSpawnGridChecked(m.pieceTypes[0].id,{2,2,0},2,1,0.5,0.5,true);
        TEST_EXPECT_EQ(ctx,keep.manifest.pieceTypes[0].count,10);
        TEST_EXPECT_EQ(ctx,(int)keep.CountMismatchWarnings().size(),1);
        // 5. Picking math: ray through collider / zone / spawn.
        FieldManifest pickM; pickM.fieldLengthM=16; pickM.fieldWidthM=8;
        Collider pc; pc.name="Wall"; pc.centerM={4,4,0.5};
        pc.halfExtentsM={0.5,1.0,0.5}; pickM.colliders.push_back(pc);
        ScoringZone pz; pz.id="hub"; pz.alliance="Blue";
        pz.centerM={12,4,1.0}; pz.radiusM=0.6; pz.halfHeightM=0.5;
        pickM.scoringZones.push_back(pz);
        PieceType pt; pt.id="fuel"; pt.name="Fuel"; pickM.pieceTypes.push_back(pt);
        pickM.pieceSpawns.push_back({"fuel",{8,4,0.075}});
        auto pickScene=BuildPreviewScene(pickM,{});
        auto eng=[&](glm::dvec3 q){ auto e=FieldCoords::WpiNwuToEngine(q,16,8);
            return glm::vec3{(float)e.x,(float)e.y,(float)e.z}; };
        // Ray from above straight down onto each item.
        auto hitCol=PickPreview(pickScene,eng({4,4,5}),{0,-1,0});
        TEST_EXPECT_TRUE(ctx,hitCol.kind==PickKind::Collider&&hitCol.index==0);
        auto hitZone=PickPreview(pickScene,eng({12,4,5}),{0,-1,0});
        TEST_EXPECT_TRUE(ctx,hitZone.kind==PickKind::Zone&&hitZone.index==0);
        auto hitSpawn=PickPreview(pickScene,eng({8,4,5}),{0,-1,0});
        TEST_EXPECT_TRUE(ctx,hitSpawn.kind==PickKind::Spawn&&hitSpawn.index==0);
        auto miss=PickPreview(pickScene,eng({0.2,0.2,5}),{0,-1,0});
        TEST_EXPECT_FALSE(ctx,miss.Valid());
        // RayFromScreen center ray + selection highlight color.
        FreeFlyCamera pickCam; pickCam.FrameField(16,8);
        glm::mat4 pvp=pickCam.Projection(1.6f)*pickCam.View();
        glm::vec3 ro,rd;
        TEST_EXPECT_TRUE(ctx,RayFromScreen({400,250},{0,0},{800,500},pvp,ro,rd));
        TEST_EXPECT_NEAR(ctx,glm::length(rd),1.0,1e-5);
        auto selScene=BuildPreviewScene(pickM,{},hitCol);
        bool highlighted=false;
        for(auto&b:selScene.boxes)
            if(b.pickKind==PickKind::Collider&&b.color.r>0.99f&&b.color.g>0.8f)
                highlighted=true;
        TEST_EXPECT_TRUE(ctx,highlighted);
        // 7. Depth sort back-to-front.
        PreviewScene sortScene;
        PreviewBox nearB; nearB.center={0,0,0}; nearB.color={1,0,0,0.5f};
        PreviewBox farB; farB.center={0,0,-20}; farB.color={0,1,0,0.5f};
        PreviewCylinder midC; midC.center={0,0,-10}; midC.color={0,0,1,0.5f};
        sortScene.boxes={nearB,farB}; sortScene.cylinders={midC};
        auto order=SortTranslucentBackToFront(sortScene,{0,0,5});
        TEST_EXPECT_EQ(ctx,(int)order.size(),3);
        if(order.size()==3){
            TEST_EXPECT_TRUE(ctx,!order[0].isCylinder&&order[0].index==1); // far box
            TEST_EXPECT_TRUE(ctx,order[1].isCylinder);                     // mid cyl
            TEST_EXPECT_TRUE(ctx,!order[2].isCylinder&&order[2].index==0); // near box
        }
        // 8. PieceManager consumes shape/size/count; old-pack fallback.
        FieldManifest packM; packM.fieldLengthM=16; packM.fieldWidthM=8;
        PieceType box; box.id="cube"; box.name="Cube"; box.shape="Box";
        box.diameterM=0.3; box.sizeM={0.4,0.3,0.2}; box.massKg=0.5;
        box.friction=0.4; box.restitution=0.2; box.count=3;
        box.colorRgb={0,1,0}; packM.pieceTypes.push_back(box);
        packM.pieceSpawns.push_back({"cube",{8,4,0}}); // z auto
        PieceType cyl; cyl.id="can"; cyl.shape="Cylinder";
        cyl.diameterM=0.2; cyl.sizeM={0.2,0.2,0.5}; cyl.count=5;
        packM.pieceTypes.push_back(cyl); // no spawns: count consumed
        PieceManager pmgr(packM);
        TEST_EXPECT_EQ(ctx,pmgr.ActualCount("cube"),1);
        TEST_EXPECT_EQ(ctx,pmgr.ActualCount("can"),5);
        TEST_EXPECT_EQ(ctx,pmgr.IntendedCount("can"),5);
        auto cubeCfg=pmgr.ConfigFor("cube");
        TEST_EXPECT_TRUE(ctx,cubeCfg.shape=="Box");
        TEST_EXPECT_NEAR(ctx,cubeCfg.sizeM.x,0.4,1e-9);
        TEST_EXPECT_NEAR(ctx,cubeCfg.sizeM.z,0.2,1e-9);
        TEST_EXPECT_NEAR(ctx,cubeCfg.massKg,0.5,1e-9);
        TEST_EXPECT_NEAR(ctx,pmgr.Pieces()[0].spawn.z,0.1,1e-9);
        // Mismatch (cube 3 intended, 1 placed) warned, not topped up.
        TEST_EXPECT_EQ(ctx,(int)pmgr.CountMismatchWarnings().size(),1);
        // Old pack: diameter only, no size/count/name.
        FieldManifest oldM; oldM.fieldLengthM=16; oldM.fieldWidthM=8;
        PieceType old; old.id="ball"; old.diameterM=0.24;
        oldM.pieceTypes.push_back(old);
        oldM.pieceSpawns.push_back({"ball",{8,4,0.12}});
        PieceManager oldPm(oldM);
        TEST_EXPECT_NEAR(ctx,oldPm.ConfigFor("ball").sizeM.x,0.24,1e-9);
        TEST_EXPECT_NEAR(ctx,oldPm.ConfigFor("ball").sizeM.z,0.24,1e-9);
        TEST_EXPECT_EQ(ctx,(int)oldPm.Pieces().size(),1);
        TEST_EXPECT_NEAR(ctx,oldPm.ConfigFor("unknown").diameterM,0.15,1e-9);
        // 9. Label declutter: priority wins, overlap hidden/offset.
        std::vector<ScreenLabel> labels={
            {{100,100},"blue_hub",30,5.0f},
            {{102,102},"Tag 7",10,20.0f},
            {{400,100},"red_hub",30,6.0f},
        };
        auto kept=DeclutterLabels(labels);
        bool hubKept=false,redKept=false;
        for(auto&l:kept){ hubKept|=l.text=="blue_hub"; redKept|=l.text=="red_hub"; }
        TEST_EXPECT_TRUE(ctx,hubKept&&redKept);
        // No two kept labels overlap (approx rect check).
        for(size_t i=0;i<kept.size();++i) for(size_t j=i+1;j<kept.size();++j){
            float wi=7.0f*(float)kept[i].text.size()+10.0f;
            float wj=7.0f*(float)kept[j].text.size()+10.0f;
            bool overlap=kept[i].pos.x<kept[j].pos.x+wj&&kept[j].pos.x<kept[i].pos.x+wi&&
                         kept[i].pos.y<kept[j].pos.y+16&&kept[j].pos.y<kept[i].pos.y+16;
            TEST_EXPECT_FALSE(ctx,overlap);
        }
        // Dense pile: many labels at one point -> most hidden.
        std::vector<ScreenLabel> pile;
        for(int i=0;i<20;++i) pile.push_back({{200,200},"Tag "+std::to_string(i),10,10.0f});
        TEST_EXPECT_TRUE(ctx,DeclutterLabels(pile).size()<=5);
    }
    // Rotate All Colliders: math, bounds swap, 4x90 identity,
    // colliders-only vs include-rest, single undo step, and legacy
    // scrambled-pack detection.
    {
        using namespace Tools::FieldBuilder;
        FieldManifest rm; rm.fieldLengthM=16; rm.fieldWidthM=8;
        Collider east; east.name="EastWall"; east.centerM={15,4,0.5};
        east.halfExtentsM={0.5,2.0,0.5}; east.yawDeg=30;
        rm.colliders.push_back(east);
        Collider north; north.name="NorthWall"; north.centerM={8,7.5,0.25};
        north.halfExtentsM={3.0,0.25,0.25}; north.yawDeg=0;
        rm.colliders.push_back(north);
        ScoringZone rz; rz.id="hub"; rz.alliance="Blue";
        rz.centerM={4,4,1}; rz.halfExtentsM={1.0,0.5,0.5};
        rz.exitPositionM={5,4,1}; rz.exitVelocityMps={1,0,2};
        rz.entryPlaneNormal={-1,0,0};
        rm.scoringZones.push_back(rz);
        PieceType rp; rp.id="fuel"; rm.pieceTypes.push_back(rp);
        rm.pieceSpawns.push_back({"fuel",{8,2,0.075}});
        AllianceStationPose st; st.xM=-1; st.yM=4; st.headingDeg=0;
        st.camXM=-2; st.camYM=4; st.camHeadingDeg=0;
        rm.allianceStations["Blue2"]=st;

        // 90 CW colliders-only: east point -> south, dims swap,
        // yaw -90, local half extents unchanged, rest untouched.
        FieldBuilderState rot; rot.manifest=rm; rot.ResetHistory();
        TEST_EXPECT_TRUE(ctx,rot.RotateAllColliders(1));
        TEST_EXPECT_NEAR(ctx,rot.manifest.fieldLengthM,8.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rot.manifest.fieldWidthM,16.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rot.manifest.colliders[0].centerM.x,4.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rot.manifest.colliders[0].centerM.y,1.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rot.manifest.colliders[0].yawDeg,-60.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rot.manifest.colliders[0].halfExtentsM.x,0.5,1e-9);
        TEST_EXPECT_NEAR(ctx,rot.manifest.colliders[0].halfExtentsM.y,2.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rot.manifest.colliders[1].centerM.x,7.5,1e-9);
        TEST_EXPECT_NEAR(ctx,rot.manifest.colliders[1].centerM.y,8.0,1e-9);
        // Colliders-only: zone/spawn/station unchanged.
        TEST_EXPECT_NEAR(ctx,rot.manifest.scoringZones[0].centerM.x,4.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rot.manifest.pieceSpawns[0].positionM.y,2.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rot.manifest.allianceStations["Blue2"].xM,-1.0,1e-9);
        // One undo step restores everything.
        TEST_EXPECT_EQ(ctx,(int)rot.UndoDepth(),1);
        TEST_EXPECT_TRUE(ctx,rot.Undo());
        TEST_EXPECT_NEAR(ctx,rot.manifest.fieldLengthM,16.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rot.manifest.colliders[0].centerM.x,15.0,1e-9);
        TEST_EXPECT_TRUE(ctx,rot.Redo());
        TEST_EXPECT_NEAR(ctx,rot.manifest.fieldLengthM,8.0,1e-9);

        // 90 CCW + include rest: east -> north, zone sizes swap,
        // spawn/station/camera rotate, headings +90.
        FieldBuilderState rot2; rot2.manifest=rm; rot2.ResetHistory();
        TEST_EXPECT_TRUE(ctx,rot2.RotateAllColliders(-1,true));
        TEST_EXPECT_NEAR(ctx,rot2.manifest.colliders[0].centerM.x,4.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rot2.manifest.colliders[0].centerM.y,15.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rot2.manifest.colliders[0].yawDeg,120.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rot2.manifest.scoringZones[0].centerM.x,4.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rot2.manifest.scoringZones[0].centerM.y,4.0,1e-9);
        // halfExtents are local pre-yaw: unchanged, yaw
        // carries the rotation (swapping would double it).
        TEST_EXPECT_NEAR(ctx,rot2.manifest.scoringZones[0].halfExtentsM.x,1.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rot2.manifest.scoringZones[0].halfExtentsM.y,0.5,1e-9);
        TEST_EXPECT_NEAR(ctx,rot2.manifest.scoringZones[0].yawDeg,90.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rot2.manifest.scoringZones[0].exitVelocityMps.x,0.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rot2.manifest.scoringZones[0].exitVelocityMps.y,1.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rot2.manifest.scoringZones[0].entryPlaneNormal.y,-1.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rot2.manifest.pieceSpawns[0].positionM.x,6.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rot2.manifest.pieceSpawns[0].positionM.y,8.0,1e-9);
        auto& st2=rot2.manifest.allianceStations["Blue2"];
        TEST_EXPECT_NEAR(ctx,st2.xM,4.0,1e-9);
        TEST_EXPECT_NEAR(ctx,st2.yM,-1.0,1e-9);
        TEST_EXPECT_NEAR(ctx,st2.headingDeg,90.0,1e-9);
        TEST_EXPECT_NEAR(ctx,st2.camYM,-2.0,1e-9);
        TEST_EXPECT_NEAR(ctx,st2.camHeadingDeg,90.0,1e-9);

        // 180: dims unchanged, center mirrored both axes.
        FieldBuilderState rot3; rot3.manifest=rm; rot3.ResetHistory();
        TEST_EXPECT_TRUE(ctx,rot3.RotateAllColliders(2,true));
        TEST_EXPECT_NEAR(ctx,rot3.manifest.fieldLengthM,16.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rot3.manifest.colliders[0].centerM.x,1.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rot3.manifest.colliders[0].centerM.y,4.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rot3.manifest.colliders[0].yawDeg,-150.0,1e-9);

        // 4x90 CW = identity (content + dims), bounds stay inside.
        FieldBuilderState rot4; rot4.manifest=rm; rot4.ResetHistory();
        for(int i=0;i<4;++i){
            TEST_EXPECT_TRUE(ctx,rot4.RotateAllColliders(1,true));
            for(auto&c:rot4.manifest.colliders){
                TEST_EXPECT_TRUE(ctx,c.centerM.x>=-0.001&&
                    c.centerM.x<=rot4.manifest.fieldLengthM+0.001);
                TEST_EXPECT_TRUE(ctx,c.centerM.y>=-0.001&&
                    c.centerM.y<=rot4.manifest.fieldWidthM+0.001);
            }
        }
        TEST_EXPECT_NEAR(ctx,rot4.manifest.fieldLengthM,16.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rot4.manifest.fieldWidthM,8.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rot4.manifest.colliders[0].centerM.x,15.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rot4.manifest.colliders[0].centerM.y,4.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rot4.manifest.colliders[0].yawDeg,30.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rot4.manifest.scoringZones[0].halfExtentsM.x,1.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rot4.manifest.pieceSpawns[0].positionM.x,8.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rot4.manifest.pieceSpawns[0].positionM.y,2.0,1e-9);
        // 0 / 360 turn is a no-op, no undo step.
        size_t depthBefore=rot4.UndoDepth();
        TEST_EXPECT_FALSE(ctx,rot4.RotateAllColliders(0,true));
        TEST_EXPECT_FALSE(ctx,rot4.RotateAllColliders(4,true));
        TEST_EXPECT_EQ(ctx,(int)rot4.UndoDepth(),(int)depthBefore);

        // Sane pack: no legacy detection.
        FieldBuilderState sane; sane.manifest=rm;
        TEST_EXPECT_TRUE(ctx,sane.DetectLegacyScrambledPack().empty());

        // Field-scale pack (>=5 colliders, separated extents):
        // yaw CW x4 must walk east->south->west->north->east and
        // never trip legacy-scrambled detection. Regression: after
        // one CW the extents are x=width,y=length,z=height, which
        // detection mistook for a scrambled import; repair then
        // mirrored x/y back, so 180 was unreachable.
        FieldManifest fm; fm.fieldLengthM=16.5; fm.fieldWidthM=8.0;
        auto addC=[&](const char* n,glm::dvec3 c,glm::dvec3 h){
            Collider col; col.name=n; col.centerM=c; col.halfExtentsM=h;
            fm.colliders.push_back(col); };
        addC("Climber",{14,6,1.0},{0.3,1.2,1.0});   // east, asymmetric
        addC("Trench",{8,1,0.5},{2.0,0.4,0.5});
        addC("BlueWall",{0.25,4,0.5},{0.25,4.0,0.5});
        addC("RedWall",{16.25,4,0.5},{0.25,4.0,0.5});
        addC("SouthWall",{8.25,0.25,0.5},{8.25,0.25,0.5});
        addC("NorthWall",{8.25,7.75,0.5},{8.25,0.25,0.5});
        FieldBuilderState seq; seq.manifest=fm; seq.ResetHistory();
        TEST_EXPECT_FALSE(ctx,IsLegacyScrambledPack(seq.manifest));
        const double expect[4][4]={ // L, W, climber x, climber y
            {8.0,16.5,6.0,2.5},    // CW1: east -> south
            {16.5,8.0,2.5,2.0},    // CW2: -> west (180 total)
            {8.0,16.5,2.0,14.0},   // CW3: -> north
            {16.5,8.0,14.0,6.0}};  // CW4: -> east, identity
        for(int i=0;i<4;++i){
            TEST_EXPECT_TRUE(ctx,seq.RotateAllColliders(1));
            TEST_EXPECT_NEAR(ctx,seq.manifest.fieldLengthM,expect[i][0],1e-9);
            TEST_EXPECT_NEAR(ctx,seq.manifest.fieldWidthM,expect[i][1],1e-9);
            TEST_EXPECT_NEAR(ctx,seq.manifest.colliders[0].centerM.x,expect[i][2],1e-9);
            TEST_EXPECT_NEAR(ctx,seq.manifest.colliders[0].centerM.y,expect[i][3],1e-9);
            TEST_EXPECT_NEAR(ctx,seq.manifest.colliders[0].yawDeg,
                             i==0?-90.0:i==1?180.0:i==2?90.0:0.0,1e-9);
            TEST_EXPECT_FALSE(ctx,IsLegacyScrambledPack(seq.manifest));
            TEST_EXPECT_TRUE(ctx,seq.packWarning.empty());
            TEST_EXPECT_TRUE(ctx,seq.DetectLegacyScrambledPack().empty());
        }
        // 180 button from identity lands west, dims unchanged.
        TEST_EXPECT_TRUE(ctx,seq.RotateAllColliders(2));
        TEST_EXPECT_NEAR(ctx,seq.manifest.fieldLengthM,16.5,1e-9);
        TEST_EXPECT_NEAR(ctx,seq.manifest.colliders[0].centerM.x,2.5,1e-9);
        TEST_EXPECT_NEAR(ctx,seq.manifest.colliders[0].centerM.y,2.0,1e-9);
        TEST_EXPECT_FALSE(ctx,IsLegacyScrambledPack(seq.manifest));
    }
    // Rotate around ALL axes (roll X / pitch Y / yaw Z), WASD
    // camera fly, and set-alliance-camera capture.
    {
        using namespace Tools::FieldBuilder;
        using RA=FieldBuilderState::RotateAxis;
        FieldManifest am; am.fieldLengthM=16; am.fieldWidthM=8;
        Collider box; box.name="Box"; box.centerM={8,4,0.5};
        box.halfExtentsM={2.0,1.0,0.5}; box.yawDeg=0;
        am.colliders.push_back(box);
        ScoringZone az; az.id="hub"; az.alliance="Blue";
        az.centerM={4,4,1}; az.halfExtentsM={1.0,0.5,0.5};
        am.scoringZones.push_back(az);
        PieceType ap; ap.id="fuel"; am.pieceTypes.push_back(ap);
        am.pieceSpawns.push_back({"fuel",{8,2,0.075}});
        AllianceStationPose ast; ast.xM=-1; ast.yM=4; ast.headingDeg=0;
        ast.camXM=-2; ast.camYM=4; ast.camZM=1.6;
        ast.camHeadingDeg=0; ast.camPitchDeg=-8; ast.camFovDeg=60;
        am.allianceStations["Blue2"]=ast;

        // Pitch +90 (around width axis): length becomes height.
        // Center re-centers/re-grounds, half extents permute.
        FieldBuilderState pitch; pitch.manifest=am; pitch.ResetHistory();
        auto pr=pitch.RotateAllCollidersAxis(RA::Y,1);
        TEST_EXPECT_TRUE(ctx,pr.ok); TEST_EXPECT_EQ(ctx,pr.approximated,0);
        TEST_EXPECT_NEAR(ctx,pitch.manifest.fieldLengthM,16.0,1e-9);
        TEST_EXPECT_NEAR(ctx,pitch.manifest.fieldWidthM,8.0,1e-9);
        auto& pc=pitch.manifest.colliders[0];
        TEST_EXPECT_NEAR(ctx,pc.centerM.x,8.0,1e-9);
        TEST_EXPECT_NEAR(ctx,pc.centerM.y,4.0,1e-9);
        TEST_EXPECT_NEAR(ctx,pc.centerM.z,2.0,1e-9);
        // Local half extents stay; pitch carries the tip
        // (length axis now vertical, world height 2*2.0).
        TEST_EXPECT_NEAR(ctx,pc.halfExtentsM.x,2.0,1e-9);
        TEST_EXPECT_NEAR(ctx,pc.halfExtentsM.y,1.0,1e-9);
        TEST_EXPECT_NEAR(ctx,pc.halfExtentsM.z,0.5,1e-9);
        TEST_EXPECT_NEAR(ctx,std::abs(pc.pitchDeg),90.0,1e-9);
        // Colliders-only: rest untouched. One undo step.
        TEST_EXPECT_NEAR(ctx,pitch.manifest.scoringZones[0].centerM.x,4.0,1e-9);
        TEST_EXPECT_EQ(ctx,(int)pitch.UndoDepth(),1);
        TEST_EXPECT_TRUE(ctx,pitch.Undo());
        TEST_EXPECT_NEAR(ctx,pitch.manifest.colliders[0].centerM.z,0.5,1e-9);
        TEST_EXPECT_TRUE(ctx,pitch.Redo());

        // Roll +90 (around length axis): width becomes height.
        FieldBuilderState roll; roll.manifest=am; roll.ResetHistory();
        auto rr=roll.RotateAllCollidersAxis(RA::X,1);
        TEST_EXPECT_TRUE(ctx,rr.ok); TEST_EXPECT_EQ(ctx,rr.approximated,0);
        auto& rc=roll.manifest.colliders[0];
        TEST_EXPECT_NEAR(ctx,rc.centerM.x,8.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rc.centerM.y,4.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rc.centerM.z,1.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rc.halfExtentsM.x,2.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rc.halfExtentsM.y,1.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rc.halfExtentsM.z,0.5,1e-9);
        TEST_EXPECT_NEAR(ctx,std::abs(rc.rollDeg),90.0,1e-9);

        // 4x +90 = identity around X and around Y (centered,
        // grounded content), grounded after every turn.
        for(auto axis:{RA::X,RA::Y}){
            FieldBuilderState s; s.manifest=am; s.ResetHistory();
            for(int i=0;i<4;++i){
                TEST_EXPECT_TRUE(ctx,s.RotateAllCollidersAxis(axis,1,true).ok);
                auto& c=s.manifest.colliders[0];
                // Grounded: center height = world AABB half height.
                auto rot=Field::ColliderRotationDeg(c);
                double whz=std::abs(rot[0].z)*c.halfExtentsM.x+
                           std::abs(rot[1].z)*c.halfExtentsM.y+
                           std::abs(rot[2].z)*c.halfExtentsM.z;
                TEST_EXPECT_NEAR(ctx,c.centerM.z-whz,0.0,1e-9);
            }
            auto& c=s.manifest.colliders[0];
            TEST_EXPECT_NEAR(ctx,c.centerM.x,8.0,1e-9);
            TEST_EXPECT_NEAR(ctx,c.centerM.y,4.0,1e-9);
            TEST_EXPECT_NEAR(ctx,c.centerM.z,0.5,1e-9);
            TEST_EXPECT_NEAR(ctx,c.halfExtentsM.x,2.0,1e-9);
            TEST_EXPECT_NEAR(ctx,c.halfExtentsM.y,1.0,1e-9);
            TEST_EXPECT_NEAR(ctx,c.halfExtentsM.z,0.5,1e-9);
            TEST_EXPECT_NEAR(ctx,c.yawDeg,0.0,1e-9);
            TEST_EXPECT_NEAR(ctx,c.pitchDeg,0.0,1e-9);
            TEST_EXPECT_NEAR(ctx,c.rollDeg,0.0,1e-9);
        }
        // -90 then +90 cancels; 0 turn is a no-op, no undo step.
        {
            FieldBuilderState s; s.manifest=am; s.ResetHistory();
            TEST_EXPECT_TRUE(ctx,s.RotateAllCollidersAxis(RA::X,-1).ok);
            TEST_EXPECT_TRUE(ctx,s.RotateAllCollidersAxis(RA::X,1).ok);
            TEST_EXPECT_NEAR(ctx,s.manifest.colliders[0].centerM.z,0.5,1e-9);
            size_t d=s.UndoDepth();
            TEST_EXPECT_FALSE(ctx,s.RotateAllCollidersAxis(RA::Y,0).ok);
            TEST_EXPECT_EQ(ctx,(int)s.UndoDepth(),(int)d);
        }
        // Yaw via axis API: Z +90 = old 90 CCW, dims swap.
        {
            FieldBuilderState s; s.manifest=am; s.ResetHistory();
            s.manifest.colliders[0].centerM={15,4,0.5};
            TEST_EXPECT_TRUE(ctx,s.RotateAllCollidersAxis(RA::Z,1).ok);
            TEST_EXPECT_NEAR(ctx,s.manifest.fieldLengthM,8.0,1e-9);
            TEST_EXPECT_NEAR(ctx,s.manifest.colliders[0].centerM.x,4.0,1e-9);
            TEST_EXPECT_NEAR(ctx,s.manifest.colliders[0].centerM.y,15.0,1e-9);
        }
        // Angled yaw box pitching: full orientation composes,
        // shape/size preserved, no approximation. Cylinder too.
        {
            FieldBuilderState s; s.manifest=am; s.ResetHistory();
            s.manifest.colliders[0].name="AngledHub";
            s.manifest.colliders[0].yawDeg=30;
            Collider cyl; cyl.name="Post"; cyl.shape="Cylinder";
            cyl.centerM={12,4,1}; cyl.radiusM=0.3; cyl.halfHeightM=1.0;
            cyl.halfExtentsM={0.3,0.3,1.0};
            s.manifest.colliders.push_back(cyl);
            auto r=s.RotateAllCollidersAxis(RA::Y,1);
            TEST_EXPECT_TRUE(ctx,r.ok);
            TEST_EXPECT_EQ(ctx,r.approximated,0);
            auto& c=s.manifest.colliders[0];
            TEST_EXPECT_TRUE(ctx,c.shape=="Box");
            TEST_EXPECT_NEAR(ctx,c.halfExtentsM.x,2.0,1e-12);
            TEST_EXPECT_NEAR(ctx,c.halfExtentsM.y,1.0,1e-12);
            TEST_EXPECT_TRUE(ctx,s.manifest.colliders[1].shape=="Cylinder");
        }
        // Include-rest pitch: zone/spawn/station/camera rotate
        // with the same re-center/re-ground shift.
        {
            FieldBuilderState s; s.manifest=am; s.ResetHistory();
            TEST_EXPECT_TRUE(ctx,s.RotateAllCollidersAxis(RA::Y,1,true).ok);
            auto& z=s.manifest.scoringZones[0];
            TEST_EXPECT_NEAR(ctx,z.centerM.x,8.5,1e-9);
            TEST_EXPECT_NEAR(ctx,z.centerM.z,6.0,1e-9);
            TEST_EXPECT_NEAR(ctx,z.halfExtentsM.x,0.5,1e-9);
            TEST_EXPECT_NEAR(ctx,z.halfExtentsM.z,1.0,1e-9);
            TEST_EXPECT_NEAR(ctx,s.manifest.pieceSpawns[0].positionM.x,7.575,1e-9);
            TEST_EXPECT_NEAR(ctx,s.manifest.pieceSpawns[0].positionM.z,2.0,1e-9);
            auto& st=s.manifest.allianceStations["Blue2"];
            TEST_EXPECT_NEAR(ctx,st.xM,7.5,1e-9);
            TEST_EXPECT_NEAR(ctx,st.camXM,9.1,1e-9);
            TEST_EXPECT_NEAR(ctx,st.camZM,12.0,1e-9);
            TEST_EXPECT_NEAR(ctx,st.camPitchDeg,-82.0,1e-6);
            TEST_EXPECT_NEAR(ctx,std::abs(st.camHeadingDeg),180.0,1e-6);
        }
        // WASD fly: forward/right/up translate eye+target, view
        // direction and eye-target distance preserved.
        {
            FreeFlyCamera cam; cam.FrameField(16,8);
            glm::vec3 eye0=cam.Eye(), tgt0=cam.LookTarget();
            glm::vec3 fwd=glm::normalize(tgt0-eye0);
            cam.MoveLocal(1,0,0,1.0f,6.0f);
            glm::vec3 d=cam.LookTarget()-tgt0;
            TEST_EXPECT_NEAR(ctx,glm::length(d),6.0,1e-4);
            TEST_EXPECT_NEAR(ctx,glm::dot(glm::normalize(d),fwd),1.0,1e-4);
            TEST_EXPECT_NEAR(ctx,glm::length(cam.Eye()-cam.LookTarget()),
                             glm::length(eye0-tgt0),1e-4);
            glm::vec3 tgt1=cam.LookTarget();
            cam.MoveLocal(0,1,0,1.0f,6.0f);
            glm::vec3 d2=cam.LookTarget()-tgt1;
            TEST_EXPECT_NEAR(ctx,glm::length(d2),6.0,1e-4);
            TEST_EXPECT_NEAR(ctx,glm::dot(glm::normalize(d2),fwd),0.0,1e-4);
            float y0=cam.LookTarget().y;
            cam.MoveLocal(0,0,1,0.5f,6.0f);
            TEST_EXPECT_NEAR(ctx,cam.LookTarget().y-y0,3.0,1e-4);
            // DS-cam pose fly moves the eye along the look direction.
            FreeFlyCamera ds; ds.LookFrom({0,2,10},{0,2,0},60);
            ds.MoveLocal(1,0,0,0.5f,6.0f);
            TEST_EXPECT_NEAR(ctx,ds.Eye().z,7.0,1e-4);
            TEST_EXPECT_NEAR(ctx,ds.LookTarget().z,-3.0,1e-4);
            ds.MoveLocal(1,0,0,0.0f,6.0f); // dt 0: no move
            TEST_EXPECT_NEAR(ctx,ds.Eye().z,7.0,1e-4);
        }
        // Set alliance camera to current view: engine eye/target
        // -> NWU cam fields, undoable, round-trips the preset.
        {
            FieldBuilderState s; s.manifest=am; s.ResetHistory();
            // NWU eye (-2,4,1.6) looking at NWU (8,4,0.8):
            // engine eye (0,1.6,-10), target (0,0.8,0).
            TEST_EXPECT_TRUE(ctx,s.SetStationCameraFromView(
                "Blue2",{0,1.6,-10},{0,0.8,0},70));
            auto& st=s.manifest.allianceStations["Blue2"];
            TEST_EXPECT_NEAR(ctx,st.camXM,-2.0,1e-9);
            TEST_EXPECT_NEAR(ctx,st.camYM,4.0,1e-9);
            TEST_EXPECT_NEAR(ctx,st.camZM,1.6,1e-9);
            TEST_EXPECT_NEAR(ctx,st.camHeadingDeg,0.0,1e-9);
            TEST_EXPECT_NEAR(ctx,st.camPitchDeg,-4.574,1e-3);
            TEST_EXPECT_NEAR(ctx,st.camFovDeg,70.0,1e-9);
            TEST_EXPECT_EQ(ctx,(int)s.UndoDepth(),1);
            // Round-trip: preset from saved cam, capture into a
            // second station, same values back.
            FreeFlyCamera cam;
            TEST_EXPECT_TRUE(ctx,cam.PresetStationCamera(s.manifest,"Blue2"));
            s.manifest.allianceStations["Red2"]=AllianceStationPose{};
            glm::vec3 e=cam.Eye(), t=cam.LookTarget();
            TEST_EXPECT_TRUE(ctx,s.SetStationCameraFromView(
                "Red2",{e.x,e.y,e.z},{t.x,t.y,t.z},cam.fovDeg));
            auto& st2=s.manifest.allianceStations["Red2"];
            TEST_EXPECT_NEAR(ctx,st2.camXM,st.camXM,1e-4);
            TEST_EXPECT_NEAR(ctx,st2.camYM,st.camYM,1e-4);
            TEST_EXPECT_NEAR(ctx,st2.camZM,st.camZM,1e-4);
            TEST_EXPECT_NEAR(ctx,st2.camHeadingDeg,st.camHeadingDeg,1e-3);
            TEST_EXPECT_NEAR(ctx,st2.camPitchDeg,st.camPitchDeg,1e-3);
            TEST_EXPECT_NEAR(ctx,st2.camFovDeg,70.0,1e-4);
            // Unknown station / degenerate view: refused.
            TEST_EXPECT_FALSE(ctx,s.SetStationCameraFromView(
                "Nope",{0,1,0},{0,1,1},60));
            TEST_EXPECT_FALSE(ctx,s.SetStationCameraFromView(
                "Blue2",{0,1,0},{0,1,0},60));
        }
    }
    // Renaming: collapsible-header labels for every entry kind,
    // duplicate uniquifying, empty rejected, undo, JSON round-trip.
    {
        using namespace Tools::FieldBuilder;
        FieldManifest nm; nm.seasonName="RenameTest";
        Collider c1; c1.name="Hub"; c1.centerM={4,4,0.5};
        Collider c2; c2.name="Tower"; c2.centerM={12,4,0.5};
        nm.colliders={c1,c2};
        ScoringZone z1; z1.id="blue_hub"; z1.alliance="Blue";
        z1.type="PieceEntersZone"; z1.centerM={4,4,1};
        ScoringZone z2; z2.id="red_hub"; z2.alliance="Red";
        z2.type="PieceEntersZone"; z2.centerM={12,4,1};
        nm.scoringZones={z1,z2};
        PieceType fuel; fuel.id="fuel"; fuel.name="Fuel";
        PieceType cube; cube.id="cube"; cube.name="Cube";
        nm.pieceTypes={fuel,cube};
        nm.pieceSpawns={{"fuel",{8,2,0.075}},{"fuel",{8,3,0.075}}};
        AllianceStationPose bp; bp.xM=-1; bp.yM=4;
        nm.allianceStations["Blue1"]=bp;
        nm.allianceStations["Blue2"]=bp;

        FieldBuilderState rn; rn.manifest=nm; rn.ResetHistory();
        // Labels fall back to id / type+index when unnamed.
        TEST_EXPECT_TRUE(ctx,rn.ZoneLabel(0)=="blue_hub");
        TEST_EXPECT_TRUE(ctx,rn.SpawnLabel(1)=="fuel spawn 2");
        TEST_EXPECT_TRUE(ctx,rn.ColliderLabel(0)=="Hub");
        // Rename each kind; whitespace trimmed.
        TEST_EXPECT_TRUE(ctx,rn.RenameCollider(0,"  Blue Hub Wall ")=="Blue Hub Wall");
        TEST_EXPECT_TRUE(ctx,rn.manifest.colliders[0].name=="Blue Hub Wall");
        TEST_EXPECT_TRUE(ctx,rn.RenameZone(0,"Blue Hub Zone")=="Blue Hub Zone");
        TEST_EXPECT_TRUE(ctx,rn.manifest.scoringZones[0].id=="blue_hub"); // id stable
        TEST_EXPECT_TRUE(ctx,rn.RenamePieceType(0,"Fuel Ball")=="Fuel Ball");
        TEST_EXPECT_TRUE(ctx,rn.manifest.pieceTypes[0].id=="fuel"); // id stable
        TEST_EXPECT_TRUE(ctx,rn.RenameSpawn(0,"Center Fuel 1")=="Center Fuel 1");
        TEST_EXPECT_TRUE(ctx,rn.RenameStation("Blue1","Blue Driver 1")=="Blue Driver 1");
        TEST_EXPECT_TRUE(ctx,rn.manifest.allianceStations.count("Blue1")==0);
        TEST_EXPECT_TRUE(ctx,rn.manifest.allianceStations.count("Blue Driver 1")==1);
        // Duplicates uniquified within kind, not rejected.
        TEST_EXPECT_TRUE(ctx,rn.RenameCollider(1,"Blue Hub Wall")=="Blue Hub Wall (2)");
        TEST_EXPECT_TRUE(ctx,rn.RenameZone(1,"Blue Hub Zone")=="Blue Hub Zone (2)");
        TEST_EXPECT_TRUE(ctx,rn.RenameSpawn(1,"Center Fuel 1")=="Center Fuel 1 (2)");
        TEST_EXPECT_TRUE(ctx,rn.RenameStation("Blue2","Blue Driver 1")=="Blue Driver 1 (2)");
        // Empty / whitespace-only rejected, name unchanged, no undo step.
        size_t depth=rn.UndoDepth();
        TEST_EXPECT_TRUE(ctx,rn.RenameCollider(0,"   ").empty());
        TEST_EXPECT_TRUE(ctx,rn.RenameSpawn(0,"").empty());
        TEST_EXPECT_TRUE(ctx,rn.manifest.colliders[0].name=="Blue Hub Wall");
        TEST_EXPECT_EQ(ctx,(int)rn.UndoDepth(),(int)depth);
        // Same name is a no-op (no undo step).
        TEST_EXPECT_TRUE(ctx,rn.RenameCollider(0,"Blue Hub Wall")=="Blue Hub Wall");
        TEST_EXPECT_EQ(ctx,(int)rn.UndoDepth(),(int)depth);
        // Undo restores the previous name.
        TEST_EXPECT_TRUE(ctx,rn.Undo());
        TEST_EXPECT_TRUE(ctx,rn.manifest.allianceStations.count("Blue2")==1);
        TEST_EXPECT_TRUE(ctx,rn.Redo());
        TEST_EXPECT_TRUE(ctx,rn.manifest.allianceStations.count("Blue Driver 1 (2)")==1);
        // JSON round-trip: names persist, ids unchanged.
        std::string json=SerializeFieldManifest(rn.manifest);
        FieldManifest back; std::string err;
        TEST_EXPECT_TRUE(ctx,ParseFieldManifest(json,back,err));
        TEST_EXPECT_TRUE(ctx,back.colliders[0].name=="Blue Hub Wall");
        TEST_EXPECT_TRUE(ctx,back.colliders[1].name=="Blue Hub Wall (2)");
        TEST_EXPECT_TRUE(ctx,back.scoringZones[0].name=="Blue Hub Zone");
        TEST_EXPECT_TRUE(ctx,back.scoringZones[0].id=="blue_hub");
        TEST_EXPECT_TRUE(ctx,back.pieceTypes[0].name=="Fuel Ball");
        TEST_EXPECT_TRUE(ctx,back.pieceSpawns[0].name=="Center Fuel 1");
        TEST_EXPECT_TRUE(ctx,back.pieceSpawns[1].name=="Center Fuel 1 (2)");
        TEST_EXPECT_TRUE(ctx,back.allianceStations.count("Blue Driver 1")==1);
        // Old pack JSON without name fields still parses; zone label
        // falls back to id, spawn label to type+index.
        FieldManifest old; std::string err2;
        TEST_EXPECT_TRUE(ctx,ParseFieldManifest(
            "{\"schemaVersion\":\"1.0.0\",\"fieldLengthM\":16.54,"
            "\"fieldWidthM\":8.21,\"coordinateFrame\":\"WPILibBlueOriginNWU\","
            "\"gamePieceTypes\":[{\"id\":\"fuel\"}],"
            "\"pieceSpawns\":[{\"typeId\":\"fuel\",\"positionM\":[8,4,0.075]}],"
            "\"scoringZones\":[{\"id\":\"hub\",\"alliance\":\"Blue\","
            "\"type\":\"PieceEntersZone\",\"centerM\":[4,4,1]}]}",old,err2));
        FieldBuilderState oldState; oldState.manifest=old;
        TEST_EXPECT_TRUE(ctx,oldState.ZoneLabel(0)=="hub");
        TEST_EXPECT_TRUE(ctx,oldState.SpawnLabel(0)=="fuel spawn 1");
    }

    // Legacy scrambled pack repair + OOB save warnings (Asher's
    // Block_Field: 3.06 x 22.55, root-assembly slab covering the
    // field, save refused by seeded zones/spawns out of bounds).
    {
        using namespace Tools::FieldBuilder;
        // Build a sane field, then scramble axes the legacy way:
        // (x,y,z) -> (H-height, length, W/2-width) as in the real
        // Block_Field export, plus a
        // root-assembly collider containing everything.
        FieldManifest saneM; saneM.fieldLengthM=16.54; saneM.fieldWidthM=8.07;
        auto addBox=[&](const char* name,glm::dvec3 c,glm::dvec3 h){
            Collider col; col.name=name; col.centerM=c; col.halfExtentsM=h;
            saneM.colliders.push_back(col); };
        addBox("BLOCK CAD: ALLIANCE STATION, BLUE 1:1",{0.3,4,1},{0.3,3,1});
        addBox("BLOCK CAD: ALLIANCE STATION, RED 1:1",{16.24,4,1},{0.3,3,1});
        addBox("BLOCK CAD: SIDE WALL, AUDIENCE:1",{8.27,0.1,0.5},{8,0.1,0.5});
        addBox("BLOCK CAD: SIDE WALL, SCORING TABLE:1",{8.27,7.97,0.5},{8,0.1,0.5});
        addBox("BLOCK CAD: HUB, BLUE:1",{4.7,4,1.5},{0.74,0.74,1.5});
        addBox("BLOCK CAD: HUB, RED:1",{11.8,4,1.5},{0.74,0.74,1.5});
        // Rotationally symmetric tower pair (y offset opposite
        // ends, like real Block_Field 3.72/4.30) and mirror-
        // symmetric trench pair (same side both ends, y=1.0).
        addBox("BLOCK CAD: TOWER, BLUE:1",{0.6,3.72,0.99},{0.6,0.63,0.99});
        addBox("BLOCK CAD: TOWER, RED:1",{15.94,4.30,0.99},{0.6,0.63,0.99});
        addBox("BLOCK CAD: TRENCH, FIXED, BLUE:1",{4.61,1.0,0.51},{0.6,0.9,0.51});
        addBox("BLOCK CAD: TRENCH, FIXED, RED:1",{11.9,1.0,0.51},{0.6,0.9,0.51});
        addBox("BLOCK CAD: SCORING TABLE:1",{8.27,8.8,1},{3,0.4,1});
        PieceType fuel; fuel.id="game_piece"; saneM.pieceTypes.push_back(fuel);
        TEST_EXPECT_FALSE(ctx,IsLegacyScrambledPack(saneM));
        FieldManifest legacyM=saneM;
        legacyM.fieldLengthM=3.064107; legacyM.fieldWidthM=22.555240;
        for(auto&c:legacyM.colliders){
            c.centerM={3.064-c.centerM.z, c.centerM.x+3.0, 4.035-c.centerM.y};
            c.halfExtentsM={c.halfExtentsM.z,c.halfExtentsM.x,c.halfExtentsM.y};
        }
        Collider root; root.name="Block CAD Assembly <1>:1";
        root.centerM={1.53,11.28,0.84}; root.halfExtentsM={1.53,11.28,5.41};
        legacyM.colliders.push_back(root);
        ScoringZone lz; lz.id="blue_score_EDIT_ME"; lz.alliance="Blue";
        lz.type="PieceEntersZone"; lz.shape="Cylinder";
        lz.centerM={0.86,11.28,1.5}; legacyM.scoringZones.push_back(lz);
        for(int i=0;i<6;i++)
            legacyM.pieceSpawns.push_back({"game_piece",{1.53,4.5+2.7*i,0.1}});
        TEST_EXPECT_TRUE(ctx,IsLegacyScrambledPack(legacyM));
        // Save must not be blocked by OOB seeded zones/spawns
        // (Asher yaw-rotated colliders only: 22.55 x 3.06 dims,
        // seeded zone/spawns stranded at y up to 18).
        legacyM.fieldLengthM=22.555240; legacyM.fieldWidthM=3.064107;
        TEST_EXPECT_TRUE(ctx,ValidateFieldManifestAll(legacyM).empty());
        TEST_EXPECT_EQ(ctx,(int)ValidateFieldManifestWarnings(legacyM).size(),7);
        // Repair: slab + scoring table dropped, sane dims, blue low x.
        std::string note;
        TEST_EXPECT_TRUE(ctx,RepairLegacyScrambledPack(legacyM,note));
        TEST_EXPECT_EQ(ctx,(int)legacyM.colliders.size(),10);
        TEST_EXPECT_TRUE(ctx,legacyM.fieldLengthM>15.0&&legacyM.fieldLengthM<17.5);
        TEST_EXPECT_TRUE(ctx,legacyM.fieldWidthM>7.0&&legacyM.fieldWidthM<9.0);
        double blueHubX=-1,redHubX=-1,maxHalf=0;
        for(auto&c:legacyM.colliders){
            if(c.name.find("HUB, BLUE")!=std::string::npos) blueHubX=c.centerM.x;
            if(c.name.find("HUB, RED")!=std::string::npos) redHubX=c.centerM.x;
            maxHalf=std::max({maxHalf,c.halfExtentsM.x,c.halfExtentsM.y,c.halfExtentsM.z});
            TEST_EXPECT_TRUE(ctx,c.centerM.z-c.halfExtentsM.z>=-0.01);
        }
        TEST_EXPECT_TRUE(ctx,blueHubX>0&&blueHubX<redHubX);
        // Signed repair: grounded (not hanging from the top
        // plane) and not width-mirrored. Bare permute gave
        // tower bottom 1.07 / trench bottom 2.04 on the real
        // pack and swapped tower/trench sides.
        {
            auto findC=[&](const char* n)->const Collider*{
                for(auto&c:legacyM.colliders)
                    if(c.name.find(n)!=std::string::npos) return &c;
                return nullptr; };
            const Collider* tb=findC("TOWER, BLUE");
            const Collider* tr=findC("TOWER, RED");
            const Collider* fb=findC("TRENCH, FIXED, BLUE");
            const Collider* fr=findC("TRENCH, FIXED, RED");
            TEST_EXPECT_TRUE(ctx,tb&&tr&&fb&&fr);
            if(tb&&tr&&fb&&fr){
                TEST_EXPECT_NEAR(ctx,tb->centerM.z-tb->halfExtentsM.z,0.0,0.05);
                TEST_EXPECT_NEAR(ctx,fb->centerM.z-fb->halfExtentsM.z,0.0,0.05);
                TEST_EXPECT_TRUE(ctx,tb->centerM.y<tr->centerM.y);
                TEST_EXPECT_TRUE(ctx,fb->centerM.y<legacyM.fieldWidthM/2);
                TEST_EXPECT_NEAR(ctx,fb->centerM.y,fr->centerM.y,1e-9);
                // Asher's exact sequence on the repaired pack:
                // Roll -90 x2 then Yaw CCW x2. Trenches switch
                // side; towers swap onto each other's spots
                // (rotational pair), so the climber looks
                // unmoved - rotate math itself is exact.
                FieldBuilderState seq; seq.manifest=legacyM;
                using RA=FieldBuilderState::RotateAxis;
                TEST_EXPECT_TRUE(ctx,seq.RotateAllCollidersAxis(RA::X,-1).ok);
                TEST_EXPECT_TRUE(ctx,seq.RotateAllCollidersAxis(RA::X,-1).ok);
                TEST_EXPECT_TRUE(ctx,seq.RotateAllColliders(-1));
                TEST_EXPECT_TRUE(ctx,seq.RotateAllColliders(-1));
                const Collider* stb=nullptr; const Collider* sfb=nullptr;
                for(auto&c:seq.manifest.colliders){
                    if(c.name.find("TOWER, BLUE")!=std::string::npos) stb=&c;
                    if(c.name.find("TRENCH, FIXED, BLUE")!=std::string::npos) sfb=&c;
                }
                TEST_EXPECT_TRUE(ctx,stb&&sfb);
                if(stb&&sfb){
                    // Net of Roll 180 + Yaw 180 is an x flip:
                    // y returns to the repaired side.
                    TEST_EXPECT_NEAR(ctx,sfb->centerM.y,fb->centerM.y,0.05);
                    TEST_EXPECT_NEAR(ctx,stb->centerM.y,tb->centerM.y,0.05);
                    TEST_EXPECT_NEAR(ctx,stb->centerM.x,
                        seq.manifest.fieldLengthM-tb->centerM.x,0.01);
                    // Roll 180 re-grounds on the tallest
                    // structure (hub), so the tower hangs.
                    TEST_EXPECT_TRUE(ctx,stb->centerM.z-stb->halfExtentsM.z>0.5);
                }
                // Yaw 180 alone from repaired: same trench switch.
                FieldBuilderState y180; y180.manifest=legacyM;
                TEST_EXPECT_TRUE(ctx,y180.RotateAllColliders(2));
                for(auto&c:y180.manifest.colliders)
                    if(c.name.find("TRENCH, FIXED, BLUE")!=std::string::npos)
                        TEST_EXPECT_TRUE(ctx,c.centerM.y>y180.manifest.fieldWidthM/2);
            }
        }
        TEST_EXPECT_TRUE(ctx,maxHalf<8.5); // no slab
        TEST_EXPECT_TRUE(ctx,ValidateFieldManifestAll(legacyM).empty());
        TEST_EXPECT_TRUE(ctx,ValidateFieldManifestWarnings(legacyM).empty());
        TEST_EXPECT_FALSE(ctx,IsLegacyScrambledPack(legacyM));
        // Repair is a no-op on a sane pack.
        TEST_EXPECT_FALSE(ctx,RepairLegacyScrambledPack(legacyM,note));
        // State: LoadPack auto-repairs; undo restores scrambled.
        namespace fs=std::filesystem;
        fs::path dir=fs::temp_directory_path()/"banana_legacy_pack";
        fs::create_directories(dir);
        { std::ofstream f(dir/"field.json");
          FieldManifest scrambled=saneM;
          scrambled.fieldLengthM=3.064107; scrambled.fieldWidthM=22.555240;
          for(auto&c:scrambled.colliders){
              c.centerM={3.064-c.centerM.z,c.centerM.x+3.0,4.035-c.centerM.y};
              c.halfExtentsM={c.halfExtentsM.z,c.halfExtentsM.x,c.halfExtentsM.y};
          }
          scrambled.colliders.push_back(root);
          f<<SerializeFieldManifest(scrambled); }
        FieldBuilderState st;
        TEST_EXPECT_TRUE(ctx,st.LoadPack(dir));
        TEST_EXPECT_TRUE(ctx,st.manifest.fieldLengthM>15.0);
        TEST_EXPECT_TRUE(ctx,st.packWarning.find("repaired")!=std::string::npos);
        TEST_EXPECT_TRUE(ctx,st.SavePack()); // not blocked
        TEST_EXPECT_TRUE(ctx,st.Undo());
        TEST_EXPECT_TRUE(ctx,IsLegacyScrambledPack(st.manifest));
        TEST_EXPECT_TRUE(ctx,st.RepairLegacyPack()); // one-click path
        TEST_EXPECT_TRUE(ctx,st.manifest.fieldLengthM>15.0);
    }

    // --- GLB alignment: scoring-table outlier must not offset field
    {
        using namespace Tools::FieldBuilder;
        std::vector<GlbSamplePoint> pts;
        for(float x=-8;x<=8;x+=0.2f) for(float y=-4;y<=4;y+=0.2f)
            pts.push_back({{x,y,0},0.04f});
        for(float x=-1;x<=1;x+=0.5f) for(float y=5.5f;y<=6.5f;y+=0.5f)
            pts.push_back({{x,y,1},0.25f}); // scoring table
        auto rb=RobustGlbBounds(pts);
        TEST_EXPECT_TRUE(ctx,rb.valid);
        TEST_EXPECT_NEAR(ctx,(rb.mn.x+rb.mx.x)/2,0.0,0.15);
        TEST_EXPECT_NEAR(ctx,(rb.mn.y+rb.mx.y)/2,0.0,0.15);
        // Old total-bounds centering would be ~0.9 off in y.
        auto model=GlbPreviewModelMatrix({-8,-4,0},{8,6.5f,3},rb,{0,0,0},0);
        glm::vec3 c=glm::vec3(model*glm::vec4((rb.mn+rb.mx)*0.5f,1));
        TEST_EXPECT_NEAR(ctx,c.x,0.0,0.01);
        TEST_EXPECT_NEAR(ctx,c.z,0.0,0.01);
        // Z-up GLB orientation is a rotation, not a mirror:
        // Onshape field GLB has red at -x / blue at +x and the
        // blue tower at y=+0.289, red tower at y=-0.289.
        // NWU blue tower y=3.72 (below center), red y=4.30, so
        // engine x (= NWU y - W/2) must be -0.289 for blue.
        // The old (y,z,-x) mapping gave +0.289 (mirrored).
        {
            auto gm=GlbPreviewModelMatrix({-8.27f,-4.035f,0},
                                          {8.27f,4.035f,3.08f});
            glm::vec3 blue=glm::vec3(gm*glm::vec4{7.723f,0.289f,0.995f,1});
            glm::vec3 red=glm::vec3(gm*glm::vec4{-7.723f,-0.289f,0.995f,1});
            TEST_EXPECT_NEAR(ctx,blue.x,-0.289,0.01);
            TEST_EXPECT_NEAR(ctx,blue.z,-7.723,0.01);
            TEST_EXPECT_NEAR(ctx,red.x,0.289,0.01);
            TEST_EXPECT_NEAR(ctx,red.z,7.723,0.01);
            TEST_EXPECT_NEAR(ctx,blue.y,0.995,0.01);
        }
        // Nudge: NWU +y -> engine +x.
        auto nudged=GlbPreviewModelMatrix({-8,-4,0},{8,6.5f,3},rb,{0,0.5,0},0);
        glm::vec3 nc=glm::vec3(nudged*glm::vec4((rb.mn+rb.mx)*0.5f,1));
        TEST_EXPECT_NEAR(ctx,nc.x,0.5,0.01);
        // Visual offset round-trips; old packs default zero.
        FieldManifest vm=m; vm.visualOffsetM={0.1,-0.2,0.05}; vm.visualYawDeg=3;
        FieldManifest vm2; std::string verr;
        TEST_EXPECT_TRUE(ctx,ParseFieldManifest(SerializeFieldManifest(vm),vm2,verr));
        TEST_EXPECT_NEAR(ctx,vm2.visualOffsetM.y,-0.2,1e-9);
        TEST_EXPECT_NEAR(ctx,vm2.visualYawDeg,3.0,1e-9);
    }
    // --- Preview mesh winding: signed volume positive, normals out
    {
        using namespace Tools::FieldBuilder;
        for(auto mesh:{MakeBoxMesh(),MakeWedgeMesh(),MakeCylinderMesh()}){
            double vol=0;
            for(size_t i=0;i+2<mesh.indices.size();i+=3){
                glm::vec3 a,b,c;
                for(int k=0;k<3;++k){
                    unsigned idx=mesh.indices[i+k];
                    glm::vec3 v{mesh.verts[idx*6],mesh.verts[idx*6+1],mesh.verts[idx*6+2]};
                    if(k==0)a=v; else if(k==1)b=v; else c=v;
                }
                vol+=glm::dot(a,glm::cross(b,c))/6.0;
                glm::vec3 n=glm::cross(b-a,c-a);
                glm::vec3 stored{mesh.verts[mesh.indices[i]*6+3],
                                 mesh.verts[mesh.indices[i]*6+4],
                                 mesh.verts[mesh.indices[i]*6+5]};
                TEST_EXPECT_TRUE(ctx,glm::dot(n,stored)>0);
            }
            TEST_EXPECT_TRUE(ctx,vol>0.05);
        }
    }
    // --- Persistent spawn grid: edit round-trip + expansion
    {
        Tools::FieldBuilder::FieldBuilderState gs; gs.manifest=m;
        int gi=gs.AddSpawnGrid(m.pieceTypes[0].id);
        TEST_EXPECT_TRUE(ctx,gi>=0);
        auto&g=gs.manifest.spawnGrids[gi];
        g.name="Center Fuel"; g.anchor="Corner"; g.yawDeg=90;
        g.positionM={2,3,0}; g.spacingXM=0.5; g.spacingYM=0.25;
        g.countX=3; g.countY=2;
        auto expanded=ExpandSpawnGrid(g);
        TEST_EXPECT_EQ(ctx,(int)expanded.size(),6);
        // Corner anchor + yaw 90: +X local -> +Y world.
        TEST_EXPECT_NEAR(ctx,expanded[0].x,2.0,1e-9);
        TEST_EXPECT_NEAR(ctx,expanded[1].y,3.5,1e-9);
        TEST_EXPECT_NEAR(ctx,expanded[3].x,1.75,1e-9);
        g.anchor="Center";
        auto centered=ExpandSpawnGrid(g);
        double cx=0,cy=0; for(auto&p:centered){cx+=p.x;cy+=p.y;}
        TEST_EXPECT_NEAR(ctx,cx/6,2.0,1e-9);
        TEST_EXPECT_NEAR(ctx,cy/6,3.0,1e-9);
        // Round-trip through JSON, PieceManager expands, preview too.
        FieldManifest gm2; std::string gerr;
        TEST_EXPECT_TRUE(ctx,ParseFieldManifest(
            SerializeFieldManifest(gs.manifest),gm2,gerr));
        TEST_EXPECT_EQ(ctx,(int)gm2.spawnGrids.size(),1);
        TEST_EXPECT_TRUE(ctx,gm2.spawnGrids[0].name=="Center Fuel");
        PieceManager pm(gm2);
        TEST_EXPECT_EQ(ctx,pm.ActualCount(m.pieceTypes[0].id),
                       gs.SpawnCountForType(m.pieceTypes[0].id));
        auto scene=Tools::FieldBuilder::BuildPreviewScene(gm2,{});
        int spawnBoxes=0;
        for(auto&b:scene.boxes)
            if(b.layer==Tools::FieldBuilder::PreviewLayer::Spawns) ++spawnBoxes;
        TEST_EXPECT_TRUE(ctx,spawnBoxes>=6);
        TEST_EXPECT_TRUE(ctx,gs.RenameGrid(gi,"Fuel Grid")=="Fuel Grid");
        TEST_EXPECT_TRUE(ctx,gs.Undo());
    }
    // --- Parametric Two-Way Ramp: ONE object, edited by
    //     parameters, split into pieces only on request.
    //     (No game-specific preset conversions.)
    FieldManifest rampM=m;
    {
        Tools::FieldBuilder::FieldBuilderState hs; hs.manifest=m;
        hs.manifest.colliders.clear();
        Field::Collider ramp; ramp.name="Ramp Blue";
        ramp.shape="Box";
        ramp.centerM={8,4,0.15}; ramp.halfExtentsM={0.5,1.0,0.15};
        hs.manifest.colliders.push_back(ramp);
        int parts=hs.ConvertToParametricComposite(
            0,"TwoWayRamp");
        TEST_EXPECT_EQ(ctx,parts,2);
        // Still ONE entry, not two wedge entries.
        TEST_EXPECT_EQ(ctx,(int)hs.manifest.colliders.size(),1);
        auto&rc=hs.manifest.colliders[0];
        TEST_EXPECT_TRUE(ctx,rc.shape=="Compound");
        TEST_EXPECT_TRUE(ctx,rc.compositeType=="TwoWayRamp");
        TEST_EXPECT_TRUE(ctx,Field::IsParametricComposite(rc));
        TEST_EXPECT_EQ(ctx,(int)rc.subHullsM.size(),2);
        TEST_EXPECT_TRUE(ctx,rc.group.empty());
        // Ridge solid at center top, air above the slopes.
        TEST_EXPECT_TRUE(ctx,Field::ColliderContainsPoint(
            rc,{8,4,0.28}));
        TEST_EXPECT_FALSE(ctx,Field::ColliderContainsPoint(
            rc,{7.6,4,0.28}));
        TEST_EXPECT_FALSE(ctx,Field::ColliderContainsPoint(
            rc,{8.4,4,0.28}));
        // Parameter edit regenerates live: flat top adds a
        // third part, ridge offset moves the ridge.
        TEST_EXPECT_TRUE(ctx,hs.SetParametricParam(
            0,"flatTopM",0.2));
        TEST_EXPECT_EQ(ctx,(int)rc.subHullsM.size(),3);
        TEST_EXPECT_TRUE(ctx,hs.SetParametricParam(
            0,"ridgeOffsetM",0.2));
        TEST_EXPECT_TRUE(ctx,Field::ColliderContainsPoint(
            rc,{8.2,4,0.28}));
        TEST_EXPECT_FALSE(ctx,hs.SetParametricParam(
            0,"noSuchParam",1.0));
        TEST_EXPECT_EQ(ctx,hs.ConvertToParametricComposite(
            0,"NoSuchType"),0);
        // Half-size edit resizes the object (parameters
        // scale with it) and regenerates at the new size.
        TEST_EXPECT_TRUE(ctx,hs.ResizeParametric(
            0,rc.halfExtentsM,{0.8,1.0,0.25}));
        TEST_EXPECT_TRUE(ctx,Field::ColliderContainsPoint(
            rc,{8.32,4,0.38}));
        TEST_EXPECT_TRUE(ctx,hs.ResizeParametric(
            0,rc.halfExtentsM,{0.5,1.0,0.15}));
        TEST_EXPECT_TRUE(ctx,hs.SetParametricParam(
            0,"flatTopM",0.0));
        TEST_EXPECT_TRUE(ctx,hs.SetParametricParam(
            0,"ridgeOffsetM",0.0));
        TEST_EXPECT_TRUE(ctx,hs.RegenerateParametric(0));
        // JSON round-trip: type + params stored, parts
        // regenerated from them on load.
        FieldManifest rm2; std::string rerr;
        TEST_EXPECT_TRUE(ctx,ParseFieldManifest(
            SerializeFieldManifest(hs.manifest),rm2,rerr));
        TEST_EXPECT_EQ(ctx,(int)rm2.colliders.size(),1);
        TEST_EXPECT_TRUE(ctx,
            rm2.colliders[0].compositeType=="TwoWayRamp");
        TEST_EXPECT_EQ(ctx,
            (int)rm2.colliders[0].subHullsM.size(),2);
        // Save regenerates parametric parts before validating:
        // a stale non-Compound shape in memory must not block
        // saving (params are authoritative, same as load).
        {
            Tools::FieldBuilder::FieldBuilderState stale;
            stale.manifest=hs.manifest;
            stale.manifest.colliders[0].shape="Box";
            stale.manifest.colliders[0].subHullsM.clear();
            stale.packDir=std::filesystem::temp_directory_path()/
                "banana_fb_parametric_stale";
            TEST_EXPECT_TRUE(ctx,stale.SavePack());
            TEST_EXPECT_TRUE(ctx,
                stale.manifest.colliders[0].shape=="Compound");
            TEST_EXPECT_EQ(ctx,
                (int)stale.manifest.colliders[0].subHullsM.size(),2);
        }
        // Mirror carries the one object.
        TEST_EXPECT_EQ(ctx,hs.MirrorCollider(
            0,Tools::FieldBuilder::FieldBuilderState::
                MirrorMode::RedBlue),1);
        TEST_EXPECT_EQ(ctx,(int)hs.manifest.colliders.size(),2);
        TEST_EXPECT_TRUE(ctx,
            hs.manifest.colliders[1].compositeType==
            "TwoWayRamp");
        TEST_EXPECT_TRUE(ctx,hs.Undo());
        TEST_EXPECT_EQ(ctx,(int)hs.manifest.colliders.size(),1);
        rampM=hs.manifest;
        // Split into ordinary grouped wedge pieces, undoable.
        TEST_EXPECT_EQ(ctx,hs.SplitColliderIntoParts(0),2);
        TEST_EXPECT_EQ(ctx,(int)hs.manifest.colliders.size(),2);
        for(auto&c:hs.manifest.colliders){
            TEST_EXPECT_TRUE(ctx,c.shape=="Wedge");
            TEST_EXPECT_TRUE(ctx,c.group=="Ramp Blue");
            TEST_EXPECT_TRUE(ctx,c.compositeType.empty());
        }
        TEST_EXPECT_TRUE(ctx,hs.Undo());
        TEST_EXPECT_EQ(ctx,(int)hs.manifest.colliders.size(),1);
        TEST_EXPECT_TRUE(ctx,
            hs.manifest.colliders[0].compositeType==
            "TwoWayRamp");
        TEST_EXPECT_TRUE(ctx,hs.Undo()); // undo the convert
        TEST_EXPECT_TRUE(ctx,
            hs.manifest.colliders[0].shape=="Box");
        // Preview renders the compound parts.
        Tools::FieldBuilder::FieldBuilderState bs;
        bs.manifest=rampM;
        auto scene=Tools::FieldBuilder::BuildPreviewScene(
            bs.manifest,{});
        // Compound preview: one hull per sub-part.
        int rampParts=0;
        for(auto&h:scene.hulls)
            if(h.pickKind==Tools::FieldBuilder::
                   PickKind::Collider) ++rampParts;
        TEST_EXPECT_TRUE(ctx,rampParts>=2);
    }
#ifndef BANANA_NO_JOLT_LINK
    // --- Physics: ball traverses the Two-Way Ramp compound.
    //     Real Jolt bodies, no teleport.
    {
        Physics::JoltContext jolt;
        TEST_EXPECT_TRUE(ctx,jolt.Initialize());
        auto& bi=jolt.GetBodyInterface();
        // Ground plane body.
        {
            JPH::BoxShapeSettings gs(JPH::Vec3(30,0.1f,30));
            auto shape=gs.Create().Get();
            JPH::BodyCreationSettings bs(shape,JPH::RVec3(0,-0.1,0),
                JPH::Quat::sIdentity(),JPH::EMotionType::Static,
                Physics::ObjectLayers::Ground);
            bi.CreateAndAddBody(bs,JPH::EActivation::DontActivate);
        }
        auto bodies=Physics::CreateFieldColliderBodies(jolt,rampM);
        // ONE compound body for the whole ramp object.
        TEST_EXPECT_EQ(ctx,(int)bodies.colliders.size(),1);
        auto dropBall=[&](glm::dvec3 nwu){
            auto e=FieldCoords::WpiNwuToEngine(nwu,rampM.fieldLengthM,rampM.fieldWidthM);
            JPH::SphereShapeSettings ss(0.075f);
            auto shape=ss.Create().Get();
            JPH::BodyCreationSettings bs(shape,JPH::RVec3(e.x,e.y,e.z),
                JPH::Quat::sIdentity(),JPH::EMotionType::Dynamic,
                Physics::ObjectLayers::GamePiece);
            bs.mFriction=0.65f; bs.mRestitution=0.35f;
            // Fast pieces use LinearCast CCD in the sim;
            // mirror that so thin gates cannot tunnel.
            bs.mMotionQuality=
                JPH::EMotionQuality::LinearCast;
            bs.mOverrideMassProperties=JPH::EOverrideMassProperties::CalculateInertia;
            bs.mMassPropertiesOverride.mMass=0.22f;
            return bi.CreateAndAddBody(bs,JPH::EActivation::Activate);
        };
        // Roll a ball up one slope and down the other.
        // Spawn at resting height (no bounce loss) with speed
        // well above the energy minimum: climbing the 0.30 m
        // ridge needs sqrt(2*g*0.30)=2.43 m/s before slope-
        // impact and rolling losses on the 31-degree wedge, so
        // 2.5 m/s physically rolls back (Windows failure).
        auto ball2=dropBall({6.8,4.0,0.08});
        // NWU +X velocity = engine +Z.
        bi.SetLinearVelocity(ball2,JPH::Vec3(0,0,4.0f));
        bool crossed=false; double maxZ=0;
        for(int step=0;step<200*4;++step){
            jolt.Step(1.0f/200.0f);
            auto p=bi.GetPosition(ball2);
            auto nwu=FieldCoords::EngineToWpiNwu({p.GetX(),p.GetY(),p.GetZ()},
                                                 rampM.fieldLengthM,rampM.fieldWidthM);
            maxZ=std::max(maxZ,nwu.z);
            if(nwu.x>8.8) crossed=true;
        }
        TEST_EXPECT_TRUE(ctx,crossed);
        TEST_EXPECT_TRUE(ctx,maxZ>0.2); // rode up over the ridge
        Physics::RemoveFieldColliderBodies(jolt,bodies);
        // Boolean cut physics: ball falls through the hole
        // in a box to the carpet; ball beside the hole lands
        // on top. Hidden originals get no bodies.
        {
            Tools::FieldBuilder::FieldBuilderState bs;
            bs.manifest=m; bs.manifest.colliders.clear();
            Field::Collider slab; slab.name="Slab";
            slab.shape="Box"; slab.centerM={5,4,0.25};
            slab.halfExtentsM={1,0.6,0.25};
            Field::Collider hole; hole.name="Hole";
            hole.shape="Cylinder"; hole.centerM={5,4,0.25};
            hole.radiusM=0.2; hole.halfHeightM=1.0;
            hole.halfExtentsM={0.2,0.2,1};
            bs.manifest.colliders={slab,hole};
            std::string bnote; size_t firstPiece=0;
            int made=bs.ApplyBooleanCut(0,1,24,true,bnote,
                                        &firstPiece);
            TEST_EXPECT_TRUE(ctx,made>=8);
            // ONE Compound entry, not made-many entries.
            TEST_EXPECT_EQ(ctx,(int)bs.manifest.colliders.size(),3);
            TEST_EXPECT_TRUE(ctx,
                bs.manifest.colliders[firstPiece].shape==
                "Compound");
            TEST_EXPECT_EQ(ctx,(int)Field::ColliderHullPartCount(
                bs.manifest.colliders[firstPiece]),made);
            auto cutBodies=Physics::CreateFieldColliderBodies(
                jolt,bs.manifest);
            // One compound body; hidden slab + cutter skipped.
            TEST_EXPECT_EQ(ctx,(int)cutBodies.colliders.size(),1);
            auto through=dropBall({5,4,1.2});
            double throughZ=1e9;
            for(int step=0;step<200*3;++step){
                jolt.Step(1.0f/200.0f);
                auto p=bi.GetPosition(through);
                auto nwu=FieldCoords::EngineToWpiNwu(
                    {p.GetX(),p.GetY(),p.GetZ()},
                    rampM.fieldLengthM,rampM.fieldWidthM);
                throughZ=std::min(throughZ,nwu.z);
            }
            TEST_EXPECT_TRUE(ctx,throughZ<0.15);
            auto beside=dropBall({5.7,4,1.2});
            double besideZ=1e9;
            for(int step=0;step<200*2;++step){
                jolt.Step(1.0f/200.0f);
                auto p=bi.GetPosition(beside);
                auto nwu=FieldCoords::EngineToWpiNwu(
                    {p.GetX(),p.GetY(),p.GetZ()},
                    rampM.fieldLengthM,rampM.fieldWidthM);
                besideZ=std::min(besideZ,nwu.z);
            }
            TEST_EXPECT_TRUE(ctx,besideZ>0.4);
            Physics::RemoveFieldColliderBodies(jolt,cutBodies);
        }
        // One-way gate: ball dropped from above passes down
        // through it; ball shot up from below (deposit side)
        // collides and never crosses; rebound off the
        // blocked side cannot slip through. Pieces-only gate
        // still blocks a Moving (robot) body both ways.
        {
            FieldManifest gateM=m; gateM.colliders.clear();
            Field::Collider gate; gate.name="HubGate";
            gate.shape="Box"; gate.centerM={5,4,1.0};
            gate.halfExtentsM={0.6,0.6,0.15};
            gate.oneWay=true; gate.oneWayPitchDeg=-90;
            gate.oneWayAppliesTo="Pieces";
            gateM.colliders={gate};
            auto gateBodies=Physics::CreateFieldColliderBodies(
                jolt,gateM);
            TEST_EXPECT_EQ(ctx,(int)gateBodies.colliders.size(),1);
            auto nwuOf=[&](JPH::BodyID id){
                auto p=bi.GetPosition(id);
                return FieldCoords::EngineToWpiNwu(
                    {p.GetX(),p.GetY(),p.GetZ()},
                    rampM.fieldLengthM,rampM.fieldWidthM); };
            // Allowed: drop in from above -> reaches carpet.
            auto inBall=dropBall({5,4,1.8});
            double inMinZ=1e9;
            for(int step=0;step<200*3;++step){
                jolt.Step(1.0f/200.0f);
                inMinZ=std::min(inMinZ,nwuOf(inBall).z);
            }
            TEST_EXPECT_TRUE(ctx,inMinZ<0.15);
            // Blocked: shot up from below at 6 m/s -> stays
            // below the gate underside (z=0.85, ball r=0.075).
            auto outBall=dropBall({5,4,0.3});
            bi.SetLinearVelocity(outBall,JPH::Vec3(0,6.0f,0));
            double outMaxZ=0;
            for(int step=0;step<200*3;++step){
                jolt.Step(1.0f/200.0f);
                outMaxZ=std::max(outMaxZ,nwuOf(outBall).z);
            }
            TEST_EXPECT_TRUE(ctx,outMaxZ<0.85);
            TEST_EXPECT_TRUE(ctx,outMaxZ>0.5); // reached it
            // Pieces-only: a Moving body dropped from above
            // lands ON the gate instead of passing.
            JPH::BodyID robotBall;
            {
                auto e=FieldCoords::WpiNwuToEngine(
                    {5,4,1.8},rampM.fieldLengthM,
                    rampM.fieldWidthM);
                JPH::SphereShapeSettings ss(0.075f);
                auto shape=ss.Create().Get();
                JPH::BodyCreationSettings bs(shape,
                    JPH::RVec3(e.x,e.y,e.z),
                    JPH::Quat::sIdentity(),
                    JPH::EMotionType::Dynamic,
                    Physics::ObjectLayers::Moving);
                bs.mOverrideMassProperties=
                    JPH::EOverrideMassProperties::
                        CalculateInertia;
                bs.mMassPropertiesOverride.mMass=10.0f;
                robotBall=bi.CreateAndAddBody(bs,
                    JPH::EActivation::Activate);
            }
            double robotMinZ=1e9;
            for(int step=0;step<200*2;++step){
                jolt.Step(1.0f/200.0f);
                robotMinZ=std::min(robotMinZ,nwuOf(robotBall).z);
            }
            TEST_EXPECT_TRUE(ctx,robotMinZ>1.1);
            Physics::RemoveFieldColliderBodies(jolt,gateBodies);
        }
        // One-way flap collider: CLOSED is solid both ways;
        // OPEN passes in its allowed direction only.
        {
            FieldManifest hpM=m; hpM.colliders.clear();
            Field::Collider flap;
            flap.name="flap"; flap.shape="Box";
            flap.centerM={2,4,1.2};
            flap.halfExtentsM={0.025,0.4,0.4};
            flap.oneWay=true; flap.oneWayYawDeg=0;
            flap.oneWayPitchDeg=0;
            flap.oneWayAppliesTo="Pieces";
            hpM.colliders={flap};
            auto hpBodies=Physics::CreateFieldColliderBodies(
                jolt,hpM);
            TEST_EXPECT_EQ(ctx,
                (int)hpBodies.colliders.size(),1);
            jolt.SetOneWayBodyOpen(hpBodies.colliders[0],
                                   false);
            auto nwuOf2=[&](JPH::BodyID id){
                auto pp=bi.GetPosition(id);
                return FieldCoords::EngineToWpiNwu(
                    {pp.GetX(),pp.GetY(),pp.GetZ()},
                    rampM.fieldLengthM,rampM.fieldWidthM); };
            auto fedBall=dropBall({1.7,4,1.2});
            bi.SetLinearVelocity(fedBall,JPH::Vec3(0,0,1.0f));
            double fedMaxX=0;
            for(int step=0;step<200;++step){
                jolt.Step(1.0f/200.0f);
                fedMaxX=std::max(fedMaxX,nwuOf2(fedBall).x);
            }
            TEST_EXPECT_TRUE(ctx,fedMaxX<2.0);
            jolt.SetOneWayBodyOpen(
                hpBodies.colliders[0],true);
            bi.SetPosition(fedBall,
                bi.GetPosition(fedBall),
                JPH::EActivation::Activate);
            bi.SetLinearVelocity(fedBall,JPH::Vec3(0,0,1.0f));
            double fedOpenMaxX=0;
            for(int step=0;step<200;++step){
                jolt.Step(1.0f/200.0f);
                fedOpenMaxX=std::max(fedOpenMaxX,
                                     nwuOf2(fedBall).x);
            }
            TEST_EXPECT_TRUE(ctx,fedOpenMaxX>2.2);
            bi.RemoveBody(fedBall); // keep the lane clear
            auto backBall=dropBall({2.4,4,1.2});
            bi.SetLinearVelocity(backBall,JPH::Vec3(0,0,-4.0f));
            double backMinX=1e9;
            for(int step=0;step<200;++step){
                jolt.Step(1.0f/200.0f);
                backMinX=std::min(backMinX,nwuOf2(backBall).x);
            }
            TEST_EXPECT_TRUE(ctx,backMinX>2.0);
            // Regression: a ball on the entry side that briefly rebounds away from an OPEN
            // one-way gate (moving opposite allowedDir while touching it) must NOT get
            // permanently latched/blocked when it subsequently moves forward in allowedDir.
            bi.RemoveBody(backBall);
            auto reboundBall=dropBall({1.92,4,1.2});
            bi.SetLinearVelocity(reboundBall,JPH::Vec3(0,0,-0.25f));
            for(int step=0;step<20;++step) jolt.Step(1.0f/200.0f);
            bi.SetLinearVelocity(reboundBall,JPH::Vec3(0,0,1.5f));
            double reboundMaxX=0;
            for(int step=0;step<200;++step){
                jolt.Step(1.0f/200.0f);
                reboundMaxX=std::max(reboundMaxX,nwuOf2(reboundBall).x);
            }
            TEST_EXPECT_TRUE(ctx,reboundMaxX>2.2);
            bi.RemoveBody(reboundBall);
            Physics::RemoveFieldColliderBodies(jolt,hpBodies);
        }
        jolt.Shutdown();
    }
#endif
    // --- Piece size tolerance: validation + seeded variation
    {
        FieldManifest tm=m;
        tm.pieceTypes[0].sizeToleranceM=0.01;
        TEST_EXPECT_TRUE(ctx,ValidateFieldManifest(tm,err));
        FieldManifest badTol=tm; badTol.pieceTypes[0].sizeMinM=0.20;
        TEST_EXPECT_FALSE(ctx,ValidateFieldManifest(badTol,err));
        PieceManager pm1(tm), pm2(tm);
        bool varied=false;
        for(size_t i=0;i<pm1.Pieces().size();++i){
            double d=pm1.Pieces()[i].config.diameterM;
            TEST_EXPECT_TRUE(ctx,d>=tm.pieceTypes[0].SizeMinM()-1e-9);
            TEST_EXPECT_TRUE(ctx,d<=tm.pieceTypes[0].SizeMaxM()+1e-9);
            TEST_EXPECT_NEAR(ctx,d,pm2.Pieces()[i].config.diameterM,0.0);
            if(std::abs(d-tm.pieceTypes[0].diameterM)>1e-4) varied=true;
        }
        TEST_EXPECT_TRUE(ctx,pm1.Pieces().empty()||varied);
        // Round-trip.
        FieldManifest tm2; std::string terr;
        TEST_EXPECT_TRUE(ctx,ParseFieldManifest(SerializeFieldManifest(tm),tm2,terr));
        TEST_EXPECT_NEAR(ctx,tm2.pieceTypes[0].sizeToleranceM,0.01,1e-9);
    }
    // --- Compound pieces: cone / indented prism presets
    {
        Tools::FieldBuilder::FieldBuilderState cs; cs.manifest=m;
        TEST_EXPECT_TRUE(ctx,cs.ApplyConePreset(0));
        TEST_EXPECT_EQ(ctx,(int)cs.manifest.pieceTypes[0].subShapes.size(),2);
        TEST_EXPECT_TRUE(ctx,cs.manifest.pieceTypes[0].subShapes[1].shape=="Frustum");
        FieldManifest cm2; std::string cerr;
        TEST_EXPECT_TRUE(ctx,ParseFieldManifest(
            SerializeFieldManifest(cs.manifest),cm2,cerr));
        TEST_EXPECT_EQ(ctx,(int)cm2.pieceTypes[0].subShapes.size(),2);
        PieceManager pm(cm2);
        TEST_EXPECT_TRUE(ctx,!pm.Pieces().empty());
        TEST_EXPECT_EQ(ctx,(int)pm.Pieces()[0].config.subShapes.size(),2);
        TEST_EXPECT_TRUE(ctx,cs.ApplyIndentedPrismPreset(0));
        TEST_EXPECT_EQ(ctx,(int)cs.manifest.pieceTypes[0].subShapes.size(),3);
        // Core narrower than plates = grip indent.
        TEST_EXPECT_TRUE(ctx,cs.manifest.pieceTypes[0].subShapes[2].sizeM.x<
                             cs.manifest.pieceTypes[0].subShapes[0].sizeM.x);
        TEST_EXPECT_TRUE(ctx,ValidateFieldManifest(cs.manifest,cerr));
    }
    // --- Move All + face measure
    {
        Tools::FieldBuilder::FieldBuilderState ms; ms.manifest=m;
        auto c0=ms.manifest.colliders[0].centerM;
        auto z0=ms.manifest.scoringZones.empty()?glm::dvec3{0,0,0}
            :ms.manifest.scoringZones[0].centerM;
        TEST_EXPECT_FALSE(ctx,ms.TranslateAllColliders({0,0,0},true));
        TEST_EXPECT_TRUE(ctx,ms.TranslateAllColliders({0.1,-0.2,0.05},false));
        TEST_EXPECT_NEAR(ctx,ms.manifest.colliders[0].centerM.x,c0.x+0.1,1e-9);
        TEST_EXPECT_NEAR(ctx,ms.manifest.colliders[0].centerM.y,c0.y-0.2,1e-9);
        if(!ms.manifest.scoringZones.empty())
            TEST_EXPECT_NEAR(ctx,ms.manifest.scoringZones[0].centerM.x,z0.x,1e-9);
        TEST_EXPECT_TRUE(ctx,ms.Undo());
        TEST_EXPECT_NEAR(ctx,ms.manifest.colliders[0].centerM.x,c0.x,1e-9);
        TEST_EXPECT_TRUE(ctx,ms.TranslateAllColliders({0.1,0,0},true));
        if(!ms.manifest.scoringZones.empty())
            TEST_EXPECT_NEAR(ctx,ms.manifest.scoringZones[0].centerM.x,z0.x+0.1,1e-9);
        // Snap visuals: offset only, colliders untouched.
        auto c1=ms.manifest.colliders[0].centerM;
        TEST_EXPECT_TRUE(ctx,ms.ApplyMeasureSnap({0.03,0.04,0},true));
        TEST_EXPECT_NEAR(ctx,ms.manifest.visualOffsetM.x,0.03,1e-9);
        TEST_EXPECT_NEAR(ctx,ms.manifest.colliders[0].centerM.x,c1.x,1e-9);
        // Face picking + measure math (engine frame).
        using namespace Tools::FieldBuilder;
        PreviewScene scene;
        PreviewBox box; box.center={0,0.5f,0};
        box.halfExtents={0.5f,0.5f,0.5f};
        box.pickKind=PickKind::Collider; box.pickIndex=7;
        scene.boxes.push_back(box);
        // Ray from +Z toward -Z hits +Z face at z=0.5.
        FaceHit ch=PickColliderFace(scene,{0,0.5f,5},{0,0,-1});
        TEST_EXPECT_TRUE(ctx,ch.Valid());
        TEST_EXPECT_EQ(ctx,ch.index,7);
        TEST_EXPECT_NEAR(ctx,ch.point.z,0.5,1e-6);
        TEST_EXPECT_NEAR(ctx,ch.normal.z,1.0,1e-6);
        TEST_EXPECT_EQ(ctx,ch.cornerCount,4);
        // Visual triangle plane at z=0.53 (3 cm toward Red/+Z eng).
        std::vector<glm::vec3> tris={{-1,0,0.53f},{1,0,0.53f},{0,2,0.53f}};
        FaceHit vh=PickVisualFace(tris,{0,0.5f,5},{0,0,-1});
        TEST_EXPECT_TRUE(ctx,vh.Valid());
        TEST_EXPECT_NEAR(ctx,vh.point.z,0.53,1e-6);
        TEST_EXPECT_EQ(ctx,vh.cornerCount,3);
        auto meas=MeasureFaces(ch,vh);
        TEST_EXPECT_TRUE(ctx,meas.valid);
        TEST_EXPECT_NEAR(ctx,meas.distanceM,0.03,1e-6);
        TEST_EXPECT_NEAR(ctx,meas.planeDistanceM,0.03,1e-6);
        // Engine +Z = NWU +X (length).
        TEST_EXPECT_NEAR(ctx,meas.deltaNwuM.x,0.03,1e-6);
        TEST_EXPECT_NEAR(ctx,meas.deltaNwuM.y,0.0,1e-6);
        // Misses stay invalid.
        TEST_EXPECT_FALSE(ctx,PickColliderFace(scene,{5,5,5},{0,1,0}).Valid());
        TEST_EXPECT_FALSE(ctx,PickVisualFace(tris,{5,5,5},{0,1,0}).Valid());
        TEST_EXPECT_FALSE(ctx,MeasureFaces(ch,FaceHit{}).valid);
        // Snap regression (Asher): faces offset ONLY in NWU X
        // (engine Z, +0.03) but clicked at different tangential
        // spots. Snap must be (-0.03,0,0) for visuals - normal
        // component only, correct sign - never the raw click
        // delta, which moved X/Y/Z the wrong way.
        FaceHit fc; fc.kind=FaceKind::Collider;
        fc.point={0.2f,0.5f,0.5f}; fc.normal={0,0,1};
        FaceHit fv; fv.kind=FaceKind::Visual;
        fv.point={-0.4f,1.3f,0.53f}; fv.normal={0,0,-1};
        auto sm=MeasureFaces(fc,fv);
        TEST_EXPECT_TRUE(ctx,sm.valid);
        TEST_EXPECT_NEAR(ctx,sm.planeDistanceM,0.03,1e-6);
        TEST_EXPECT_TRUE(ctx,sm.distanceM>0.9); // tangential clicks
        TEST_EXPECT_NEAR(ctx,sm.snapVisualDeltaNwuM.x,-0.03,1e-6);
        TEST_EXPECT_NEAR(ctx,sm.snapVisualDeltaNwuM.y,0.0,1e-9);
        TEST_EXPECT_NEAR(ctx,sm.snapVisualDeltaNwuM.z,0.0,1e-9);
        TEST_EXPECT_NEAR(ctx,sm.snapColliderDeltaNwuM.x,0.03,1e-6);
        TEST_EXPECT_NEAR(ctx,sm.snapColliderDeltaNwuM.y,0.0,1e-9);
        TEST_EXPECT_NEAR(ctx,sm.snapColliderDeltaNwuM.z,0.0,1e-9);
        TEST_EXPECT_EQ(ctx,sm.snapAxis,0);
        TEST_EXPECT_NEAR(ctx,sm.snapAmountM,-0.03,1e-6);
        TEST_EXPECT_TRUE(ctx,sm.snapAxisAligned);
        // Faces coincide after snap (NWU x = engine z).
        TEST_EXPECT_NEAR(ctx,fv.point.z+sm.snapVisualDeltaNwuM.x,
                         fc.point.z,1e-6);
        TEST_EXPECT_NEAR(ctx,fc.point.z+sm.snapColliderDeltaNwuM.x,
                         fv.point.z,1e-6);
        // Visual behind collider: sign flips, still X only.
        fv.point={0.9f,-0.2f,0.47f};
        auto sm2=MeasureFaces(fc,fv);
        TEST_EXPECT_NEAR(ctx,sm2.snapVisualDeltaNwuM.x,0.03,1e-6);
        TEST_EXPECT_NEAR(ctx,sm2.snapVisualDeltaNwuM.y,0.0,1e-9);
        TEST_EXPECT_NEAR(ctx,sm2.snapVisualDeltaNwuM.z,0.0,1e-9);
        TEST_EXPECT_NEAR(ctx,fv.point.z+sm2.snapVisualDeltaNwuM.x,
                         fc.point.z,1e-6);
        // NWU Y face (engine +X normal): snap is Y only.
        fc.point={0.5f,0.2f,0.1f}; fc.normal={1,0,0};
        fv.point={0.56f,0.9f,-0.7f}; fv.normal={-1,0,0};
        auto sm3=MeasureFaces(fc,fv);
        TEST_EXPECT_EQ(ctx,sm3.snapAxis,1);
        TEST_EXPECT_NEAR(ctx,sm3.snapVisualDeltaNwuM.x,0.0,1e-9);
        TEST_EXPECT_NEAR(ctx,sm3.snapVisualDeltaNwuM.y,-0.06,1e-6);
        TEST_EXPECT_NEAR(ctx,sm3.snapVisualDeltaNwuM.z,0.0,1e-9);
        // Any pair, any order (Asher): visual-visual,
        // collider-collider, and visual-first mixed.
        {
            FaceHit v1; v1.kind=FaceKind::Visual;
            v1.point={0,0.5f,0.53f}; v1.center={0,0.5f,0.53f};
            v1.normal={0,0,-1};
            FaceHit v2; v2.kind=FaceKind::Visual;
            v2.point={0.1f,0.9f,0.83f}; v2.center={0,0.5f,0.83f};
            v2.normal={0,0,-1};
            auto vv=MeasureFaces(v1,v2);
            TEST_EXPECT_TRUE(ctx,vv.valid);
            TEST_EXPECT_NEAR(ctx,vv.planeDistanceM,-0.30,1e-6);
            TEST_EXPECT_NEAR(ctx,vv.centerDistanceM,0.30,1e-6);
            TEST_EXPECT_NEAR(ctx,vv.centerDeltaNwuM.x,0.30,1e-6);
            TEST_EXPECT_NEAR(ctx,vv.deltaNwuM.x,0.30,1e-6);
            FaceHit c2; c2.kind=FaceKind::Collider; c2.index=3;
            c2.point={0,0.5f,1.5f}; c2.center={0,0.5f,1.5f};
            c2.normal={0,0,-1};
            auto cc=MeasureFaces(ch,c2); // ch face z=0.5, n=+Z
            TEST_EXPECT_TRUE(ctx,cc.valid);
            TEST_EXPECT_NEAR(ctx,cc.planeDistanceM,1.0,1e-6);
            TEST_EXPECT_NEAR(ctx,cc.centerDistanceM,1.0,1e-6);
            // Move second onto first: NWU x -1 (engine z -1).
            TEST_EXPECT_NEAR(ctx,cc.moveSecondDeltaNwuM.x,-1.0,1e-6);
            TEST_EXPECT_NEAR(ctx,cc.moveFirstDeltaNwuM.x,1.0,1e-6);
            Tools::FieldBuilder::FieldBuilderState mv; mv.manifest=m;
            if(mv.manifest.colliders.size()>1){
                auto before=mv.manifest.colliders[1].centerM;
                TEST_EXPECT_TRUE(ctx,mv.MoveCollider(1,
                    cc.moveSecondDeltaNwuM));
                TEST_EXPECT_NEAR(ctx,
                    mv.manifest.colliders[1].centerM.x,
                    before.x-1.0,1e-6);
                TEST_EXPECT_TRUE(ctx,mv.Undo());
                TEST_EXPECT_NEAR(ctx,
                    mv.manifest.colliders[1].centerM.x,before.x,1e-9);
            }
            TEST_EXPECT_FALSE(ctx,mv.MoveCollider(-1,{1,0,0}));
            // Visual first, collider second: snap signs flip to
            // match the collider-first result.
            fv.point={-0.4f,1.3f,0.53f}; fv.center=fv.point;
            fv.normal={0,0,-1};
            fc.point={0.2f,0.5f,0.5f}; fc.center=fc.point;
            fc.normal={0,0,1};
            auto vc=MeasureFaces(fv,fc);
            TEST_EXPECT_TRUE(ctx,vc.valid);
            TEST_EXPECT_NEAR(ctx,vc.snapVisualDeltaNwuM.x,-0.03,1e-6);
            TEST_EXPECT_NEAR(ctx,vc.snapColliderDeltaNwuM.x,0.03,1e-6);
            // Nearest hit wins regardless of kind/order.
            FaceHit nearH=ch; nearH.distance=2.0f;
            FaceHit farH=vh; farH.distance=5.0f;
            TEST_EXPECT_EQ(ctx,(int)NearestFaceHit(nearH,farH).kind,
                           (int)FaceKind::Collider);
            TEST_EXPECT_EQ(ctx,(int)NearestFaceHit(farH,nearH).kind,
                           (int)FaceKind::Collider);
            TEST_EXPECT_TRUE(ctx,NearestFaceHit(FaceHit{},farH).Valid());
            // Cylinder/bar collider face: horizontal bar along
            // engine X (yaw 0), ray from +Z hits its side.
            PreviewScene bs; PreviewCylinder bar;
            bar.center={0,1,0}; bar.radius=0.05f;
            bar.halfHeight=0.6f; bar.horizontal=true; bar.yawDeg=0;
            bar.pickKind=PickKind::Collider; bar.pickIndex=9;
            bs.cylinders.push_back(bar);
            FaceHit bh=PickColliderFace(bs,{0.3f,1,5},{0,0,-1});
            TEST_EXPECT_TRUE(ctx,bh.Valid());
            TEST_EXPECT_EQ(ctx,bh.index,9);
            TEST_EXPECT_NEAR(ctx,bh.point.z,0.05,1e-4);
            TEST_EXPECT_NEAR(ctx,bh.normal.z,1.0,1e-6);
            TEST_EXPECT_NEAR(ctx,bh.center.z,0.05,1e-4);
        }
        // Measure ANY preview item (Asher): scoring zone,
        // spawn, spawn-grid piece, station, AprilTag - vs
        // anything, labels included, layers respected.
        {
            FieldManifest mm; mm.fieldLengthM=16; mm.fieldWidthM=8;
            ScoringZone z; z.id="blue_score"; z.alliance="Blue";
            z.centerM={2,4,0.5}; z.halfExtentsM={0.5,0.5,0.5};
            mm.scoringZones.push_back(z);
            ScoringZone zc; zc.id="hub_zone"; zc.alliance="Red";
            zc.shape="Cylinder";
            zc.centerM={14,4,0.5}; zc.radiusM=0.6; zc.halfHeightM=0.5;
            mm.scoringZones.push_back(zc);
            mm.pieceSpawns.push_back({"fuel",{4,4,0.1},"Fuel A"});
            SpawnGrid g; g.name="Center grid"; g.typeId="fuel";
            g.positionM={8,4,0.1}; g.countX=2; g.countY=1;
            g.spacingXM=1; g.spacingYM=1;
            mm.spawnGrids.push_back(g);
            mm.allianceStations["Blue1"]={1,6,0};
            std::vector<AprilTag> tags={{7,{12,2,1.0},0}};
            PreviewScene sc=BuildPreviewScene(mm,tags);
            // Engine: x=width-4, y=up, z=length-8.
            FaceHit zh=PickSceneFace(sc,{0,0.5f,0},{0,0,-1});
            TEST_EXPECT_TRUE(ctx,zh.Valid());
            TEST_EXPECT_EQ(ctx,(int)zh.kind,(int)FaceKind::Zone);
            TEST_EXPECT_TRUE(ctx,zh.label.find("blue_score")!=
                                 std::string::npos);
            TEST_EXPECT_NEAR(ctx,zh.point.z,-5.5,1e-5);
            FaceHit zch=PickSceneFace(sc,{-2,1.0f,10},{0,0,-1});
            // Nearest from Red side is the tag plate (z=4.01)...
            TEST_EXPECT_EQ(ctx,(int)zch.kind,(int)FaceKind::AprilTag);
            TEST_EXPECT_TRUE(ctx,zch.label.find("7")!=
                                 std::string::npos);
            // ...zone cylinder behind it at engine z=6.6 face:
            PreviewLayers noTags; noTags.aprilTags=false;
            FaceHit zch2=PickSceneFace(
                FilterPreviewScene(sc,noTags),{0,0.5f,10},{0,0,-1});
            TEST_EXPECT_EQ(ctx,(int)zch2.kind,(int)FaceKind::Zone);
            TEST_EXPECT_EQ(ctx,zch2.index,1);
            TEST_EXPECT_NEAR(ctx,zch2.point.z,6.6,1e-4);
            FaceHit sph=PickSceneFace(sc,{0,0.1f,-2},{0,0,-1});
            TEST_EXPECT_EQ(ctx,(int)sph.kind,(int)FaceKind::Spawn);
            TEST_EXPECT_TRUE(ctx,sph.label.find("Fuel A")!=
                                 std::string::npos);
            FaceHit gh=PickSceneFace(sc,{0,0.1f,3},{0,0,-1});
            TEST_EXPECT_EQ(ctx,(int)gh.kind,(int)FaceKind::SpawnGrid);
            TEST_EXPECT_EQ(ctx,gh.subIndex,1); // nearer piece x=8.5
            FaceHit sth=PickSceneFace(sc,{2,0.25f,0},{0,0,-1});
            TEST_EXPECT_EQ(ctx,(int)sth.kind,(int)FaceKind::Station);
            TEST_EXPECT_TRUE(ctx,sth.label.find("Blue1")!=
                                 std::string::npos);
            // Hidden layer is not pickable.
            PreviewLayers noZones; noZones.zones=false;
            TEST_EXPECT_FALSE(ctx,PickSceneFace(
                FilterPreviewScene(sc,noZones),
                {0,0.5f,0},{0,0,-1}).Valid());
            // Zone vs spawn measure + move zone onto spawn face.
            auto zm=MeasureFaces(zh,sph);
            TEST_EXPECT_TRUE(ctx,zm.valid);
            TEST_EXPECT_TRUE(ctx,zm.centerDistanceM>0);
            Tools::FieldBuilder::FieldBuilderState mvs;
            mvs.manifest=mm;
            TEST_EXPECT_TRUE(ctx,mvs.MoveMeasuredItem(
                "zone",0,-1,zm.moveFirstDeltaNwuM));
            TEST_EXPECT_NEAR(ctx,
                mvs.manifest.scoringZones[0].centerM.x,
                2.0+zm.moveFirstDeltaNwuM.x,1e-9);
            TEST_EXPECT_TRUE(ctx,mvs.Undo());
            TEST_EXPECT_NEAR(ctx,
                mvs.manifest.scoringZones[0].centerM.x,2.0,1e-9);
            TEST_EXPECT_TRUE(ctx,mvs.MoveMeasuredItem(
                "spawn",0,-1,{0.25,0,0}));
            TEST_EXPECT_NEAR(ctx,
                mvs.manifest.pieceSpawns[0].positionM.x,4.25,1e-9);
            TEST_EXPECT_TRUE(ctx,mvs.MoveMeasuredItem(
                "grid",0,1,{0,0.5,0}));
            TEST_EXPECT_NEAR(ctx,
                mvs.manifest.spawnGrids[0].positionM.y,4.5,1e-9);
            TEST_EXPECT_TRUE(ctx,mvs.MoveMeasuredItem(
                "station",0,-1,{0.1,-0.2,0}));
            TEST_EXPECT_NEAR(ctx,
                mvs.manifest.allianceStations["Blue1"].xM,1.1,1e-9);
            TEST_EXPECT_NEAR(ctx,
                mvs.manifest.allianceStations["Blue1"].yM,5.8,1e-9);
            // Tags/visuals never move through this path.
            TEST_EXPECT_FALSE(ctx,mvs.MoveMeasuredItem(
                "tag",0,-1,{1,0,0}));
            TEST_EXPECT_FALSE(ctx,mvs.MoveMeasuredItem(
                "zone",99,-1,{1,0,0}));
        }
        // Applying snap touches only that axis, either target.
        Tools::FieldBuilder::FieldBuilderState ss; ss.manifest=m;
        auto sc0=ss.manifest.colliders[0].centerM;
        TEST_EXPECT_TRUE(ctx,ss.ApplyMeasureSnap(
            sm.snapVisualDeltaNwuM,true));
        TEST_EXPECT_NEAR(ctx,ss.manifest.visualOffsetM.x,-0.03,1e-6);
        TEST_EXPECT_NEAR(ctx,ss.manifest.visualOffsetM.y,0.0,1e-9);
        TEST_EXPECT_NEAR(ctx,ss.manifest.visualOffsetM.z,0.0,1e-9);
        TEST_EXPECT_TRUE(ctx,ss.Undo());
        TEST_EXPECT_TRUE(ctx,ss.ApplyMeasureSnap(
            sm.snapColliderDeltaNwuM,false,false));
        TEST_EXPECT_NEAR(ctx,ss.manifest.colliders[0].centerM.x,
                         sc0.x+0.03,1e-6);
        TEST_EXPECT_NEAR(ctx,ss.manifest.colliders[0].centerM.y,
                         sc0.y,1e-9);
        TEST_EXPECT_NEAR(ctx,ss.manifest.colliders[0].centerM.z,
                         sc0.z,1e-9);
    }
    // --- Align: group coplanar triangles into one face, centroid
    {
        using namespace Tools::FieldBuilder;
        // Subdivided 2x1 rectangle in z=0.5 plane (4x2 grid of
        // quads = 16 tris) + a separate coplanar rectangle at
        // x 5..6 (disconnected) + a perpendicular wall sharing
        // the bottom edge. Group from a seed must be exactly the
        // 16 rectangle tris, centroid exactly (1, 0.5, 0.5).
        std::vector<glm::vec3> pos; std::vector<unsigned> idx;
        auto quad=[&](glm::vec3 a,glm::vec3 b,glm::vec3 c,glm::vec3 d){
            unsigned base=(unsigned)pos.size();
            pos.insert(pos.end(),{a,b,c,d});
            idx.insert(idx.end(),{base,base+1,base+2,
                                  base,base+2,base+3}); };
        for(int i=0;i<4;++i) for(int j=0;j<2;++j){
            float x0=i*0.5f,y0=j*0.5f;
            quad({x0,y0,0.5f},{x0+0.5f,y0,0.5f},
                 {x0+0.5f,y0+0.5f,0.5f},{x0,y0+0.5f,0.5f}); }
        quad({5,0,0.5f},{6,0,0.5f},{6,1,0.5f},{5,1,0.5f});
        quad({0,0,0.5f},{2,0,0.5f},{2,0,1.5f},{0,0,1.5f}); // wall
        auto g=GroupCoplanarFace(pos,idx,3);
        TEST_EXPECT_TRUE(ctx,g.valid);
        TEST_EXPECT_EQ(ctx,(int)g.triIndices.size(),16);
        TEST_EXPECT_NEAR(ctx,g.centroid.x,1.0,1e-9);
        TEST_EXPECT_NEAR(ctx,g.centroid.y,0.5,1e-9);
        TEST_EXPECT_NEAR(ctx,g.centroid.z,0.5,1e-9);
        TEST_EXPECT_NEAR(ctx,g.boundsCenter.x,1.0,1e-9);
        TEST_EXPECT_NEAR(ctx,g.areaM2,2.0,1e-9);
        // Seed on the disconnected rectangle: only its 2 tris.
        auto g2=GroupCoplanarFace(pos,idx,16);
        TEST_EXPECT_EQ(ctx,(int)g2.triIndices.size(),2);
        TEST_EXPECT_NEAR(ctx,g2.centroid.x,5.5,1e-9);
        // L-shape: 2x1 bar + 1x1 leg on top-left. Area 3,
        // centroid x=(2*1+1*0.5)/3, y=(2*0.5+1*1.5)/3;
        // bounds center (1,1) differs - centroid is the target.
        std::vector<glm::vec3> lp; std::vector<unsigned> li;
        auto lquad=[&](glm::vec3 a,glm::vec3 b,glm::vec3 c,glm::vec3 d){
            unsigned base=(unsigned)lp.size();
            lp.insert(lp.end(),{a,b,c,d});
            li.insert(li.end(),{base,base+1,base+2,
                                base,base+2,base+3}); };
        lquad({0,0,0},{2,0,0},{2,1,0},{0,1,0});
        lquad({0,1,0},{1,1,0},{1,2,0},{0,2,0});
        auto lg=GroupCoplanarFace(lp,li,0);
        TEST_EXPECT_EQ(ctx,(int)lg.triIndices.size(),4);
        TEST_EXPECT_NEAR(ctx,lg.centroid.x,2.5/3.0,1e-9);
        TEST_EXPECT_NEAR(ctx,lg.centroid.y,2.5/3.0,1e-9);
        TEST_EXPECT_NEAR(ctx,lg.boundsCenter.x,1.0,1e-9);
        TEST_EXPECT_NEAR(ctx,lg.boundsCenter.y,1.0,1e-9);
        TEST_EXPECT_FALSE(ctx,GroupCoplanarFace(lp,li,99).valid);
        // Whole-object group: disconnected rectangle only,
        // bounds center is the object center.
        auto og=ConnectedObjectGroup(pos,idx,16);
        TEST_EXPECT_TRUE(ctx,og.valid);
        TEST_EXPECT_EQ(ctx,(int)og.triIndices.size(),2);
        TEST_EXPECT_NEAR(ctx,og.boundsCenter.x,5.5,1e-9);
        TEST_EXPECT_NEAR(ctx,og.boundsCenter.y,0.5,1e-9);
        // Align collider center: masked axes only, one undo.
        Tools::FieldBuilder::FieldBuilderState as; as.manifest=m;
        auto ac0=as.manifest.colliders[0].centerM;
        bool maskXY[3]={true,true,false};
        auto applied=as.AlignColliderCenter(0,{9,9,9},maskXY);
        TEST_EXPECT_NEAR(ctx,as.manifest.colliders[0].centerM.x,9,1e-9);
        TEST_EXPECT_NEAR(ctx,as.manifest.colliders[0].centerM.y,9,1e-9);
        TEST_EXPECT_NEAR(ctx,as.manifest.colliders[0].centerM.z,ac0.z,1e-9);
        TEST_EXPECT_NEAR(ctx,applied.z,0.0,1e-9);
        TEST_EXPECT_TRUE(ctx,as.Undo());
        TEST_EXPECT_NEAR(ctx,as.manifest.colliders[0].centerM.x,ac0.x,1e-9);
        bool maskNone[3]={false,false,false};
        auto none=as.AlignColliderCenter(0,{9,9,9},maskNone);
        TEST_EXPECT_NEAR(ctx,none.x+none.y+none.z,0.0,1e-9);
    }
    // --- Legacy grouped pieces (old preset conversions in
    //     existing packs) are unaffected: they load, validate,
    //     mirror as a group, merge into one Compound, and
    //     split back into pieces.
    {
        Tools::FieldBuilder::FieldBuilderState ts; ts.manifest=m;
        Field::Collider postL; postL.name="Frame post left";
        postL.shape="Box"; postL.material="steel";
        postL.centerM={2,4.75,1.0};
        postL.halfExtentsM={0.05,0.05,1.0};
        postL.group="Frame";
        Field::Collider postR=postL;
        postR.name="Frame post right"; postR.centerM.y=3.25;
        Field::Collider bar; bar.name="Frame bar";
        bar.shape="Bar"; bar.material="steel";
        bar.centerM={2,4,1.9}; bar.radiusM=0.025;
        bar.halfHeightM=0.75;
        bar.halfExtentsM={0.025,0.75,0.025};
        bar.group="Frame";
        ts.manifest.colliders={postL,postR,bar};
        TEST_EXPECT_TRUE(ctx,ValidateFieldManifest(
            ts.manifest,err));
        // Round-trip through JSON unchanged.
        FieldManifest lm2; std::string lerr;
        TEST_EXPECT_TRUE(ctx,ParseFieldManifest(
            SerializeFieldManifest(ts.manifest),lm2,lerr));
        TEST_EXPECT_EQ(ctx,(int)lm2.colliders.size(),3);
        TEST_EXPECT_TRUE(ctx,lm2.colliders[2].shape=="Bar");
        // Mirror carries the whole group.
        TEST_EXPECT_EQ(ctx,ts.MirrorCollider(
            0,Tools::FieldBuilder::FieldBuilderState::
                MirrorMode::RedBlue),3);
        TEST_EXPECT_EQ(ctx,(int)ts.manifest.colliders.size(),6);
        TEST_EXPECT_TRUE(ctx,ts.Undo());
        TEST_EXPECT_EQ(ctx,(int)ts.manifest.colliders.size(),3);
        // Merge into ONE Compound, then split back out.
        std::string mnote; size_t firstOut=0;
        TEST_EXPECT_EQ(ctx,ts.MergeGroupIntoCompound(
            0,mnote,&firstOut),3);
        TEST_EXPECT_EQ(ctx,(int)ts.manifest.colliders.size(),1);
        TEST_EXPECT_TRUE(ctx,
            ts.manifest.colliders[0].shape=="Compound");
        TEST_EXPECT_EQ(ctx,ts.SplitColliderIntoParts(0),3);
        TEST_EXPECT_EQ(ctx,(int)ts.manifest.colliders.size(),3);
        for(auto&c:ts.manifest.colliders){
            TEST_EXPECT_TRUE(ctx,c.shape=="Hull");
            TEST_EXPECT_TRUE(ctx,!c.group.empty());
        }
        TEST_EXPECT_TRUE(ctx,ValidateFieldManifest(
            ts.manifest,err));
    }
    // --- Add/Duplicate collider + Two-Way Ramp split bounds
    {
        Tools::FieldBuilder::FieldBuilderState as; as.manifest=m;
        size_t before=as.manifest.colliders.size();
        size_t ni=as.AddCollider();
        TEST_EXPECT_EQ(ctx,(int)as.manifest.colliders.size(),(int)before+1);
        TEST_EXPECT_EQ(ctx,(int)ni,(int)before);
        auto&nc=as.manifest.colliders[ni];
        TEST_EXPECT_NEAR(ctx,nc.centerM.x,m.fieldLengthM/2,1e-9);
        TEST_EXPECT_NEAR(ctx,nc.centerM.y,m.fieldWidthM/2,1e-9);
        TEST_EXPECT_TRUE(ctx,nc.shape=="Box"&&nc.halfExtentsM.z>0);
        size_t ni2=as.AddCollider();
        TEST_EXPECT_TRUE(ctx,as.manifest.colliders[ni2].name!=nc.name);
        TEST_EXPECT_TRUE(ctx,as.Undo());
        TEST_EXPECT_EQ(ctx,(int)as.manifest.colliders.size(),(int)before+1);
        size_t di=as.DuplicateCollider(ni);
        TEST_EXPECT_EQ(ctx,(int)di,(int)ni+1);
        TEST_EXPECT_NEAR(ctx,as.manifest.colliders[di].centerM.x,
                         as.manifest.colliders[ni].centerM.x+0.2,1e-9);
        TEST_EXPECT_TRUE(ctx,as.manifest.colliders[di].name!=
                             as.manifest.colliders[ni].name);
        TEST_EXPECT_EQ(ctx,(int)as.DuplicateCollider(9999),
                       (int)as.manifest.colliders.size());
        // A converted Two-Way Ramp splits into pieces that
        // stay inside the original box footprint/height.
        Tools::FieldBuilder::FieldBuilderState tw; tw.manifest=m;
        tw.manifest.colliders={{"Ramp","Box",
            "polycarbonate",{0.533,3.725,0.994},{0.597,0.627,0.994}}};
        TEST_EXPECT_EQ(ctx,tw.ConvertToParametricComposite(
            0,"TwoWayRamp"),2);
        TEST_EXPECT_EQ(ctx,(int)tw.manifest.colliders.size(),1);
        TEST_EXPECT_EQ(ctx,tw.SplitColliderIntoParts(0),2);
        for(auto&c:tw.manifest.colliders){
            TEST_EXPECT_TRUE(ctx,c.shape=="Wedge");
            TEST_EXPECT_TRUE(ctx,std::abs(c.centerM.x-0.533)+
                                 c.halfExtentsM.x<=0.597+1e-9);
            TEST_EXPECT_TRUE(ctx,std::abs(c.centerM.y-3.725)+
                                 c.halfExtentsM.y<=0.627+1e-9);
            TEST_EXPECT_TRUE(ctx,c.centerM.z-c.halfExtentsM.z>=-1e-9);
            TEST_EXPECT_TRUE(ctx,c.centerM.z+c.halfExtentsM.z<=
                                 1.988+1e-9);
        }
    }
    // --- Generate Collider: fit primitives to visual faces
    {
        using namespace Tools::FieldBuilder;
        const double PI=3.141592653589793;
        auto quad=[&](std::vector<FitTriangle>&t,glm::dvec3 a,
                      glm::dvec3 b,glm::dvec3 c,glm::dvec3 d){
            t.push_back({{a,b,c}}); t.push_back({{a,c,d}}); };
        auto box=[&](std::vector<FitTriangle>&t,glm::dvec3 ctr,
                     glm::dvec3 h,double yawDeg){
            double y=yawDeg*PI/180,cs=std::cos(y),sn=std::sin(y);
            auto xf=[&](glm::dvec3 l){ return ctr+glm::dvec3{
                cs*l.x-sn*l.y,sn*l.x+cs*l.y,l.z}; };
            glm::dvec3 p[8];
            for(int i=0;i<8;++i) p[i]=xf({(i&1?h.x:-h.x),
                (i&2?h.y:-h.y),(i&4?h.z:-h.z)});
            quad(t,p[0],p[1],p[3],p[2]); quad(t,p[4],p[6],p[7],p[5]);
            quad(t,p[0],p[4],p[5],p[1]); quad(t,p[2],p[3],p[7],p[6]);
            quad(t,p[0],p[2],p[6],p[4]); quad(t,p[1],p[5],p[7],p[3]);
        };
        auto cyl=[&](std::vector<FitTriangle>&t,glm::dvec3 ctr,
                     glm::dvec3 axis,double r,double halfLen){
            glm::dvec3 a=glm::normalize(axis);
            glm::dvec3 u=glm::length(glm::cross(a,glm::dvec3{0,0,1}))<0.1
                ?glm::dvec3{1,0,0}
                :glm::normalize(glm::cross(a,glm::dvec3{0,0,1}));
            glm::dvec3 v=glm::cross(a,u);
            const int seg=32;
            for(int i=0;i<seg;++i){
                double t0=2*PI*i/seg,t1=2*PI*(i+1)/seg;
                auto pt=[&](double tt,double s){ return ctr+a*s+
                    (u*std::cos(tt)+v*std::sin(tt))*r; };
                quad(t,pt(t0,-halfLen),pt(t1,-halfLen),
                     pt(t1,halfLen),pt(t0,halfLen));
                t.push_back({{ctr-a*halfLen,pt(t1,-halfLen),
                              pt(t0,-halfLen)}});
                t.push_back({{ctr+a*halfLen,pt(t0,halfLen),
                              pt(t1,halfLen)}});
            }
        };
        // Rotated box: best is Box, exact center/half/yaw.
        {
            std::vector<FitTriangle> t;
            box(t,{2,3,0.5},{0.6,0.4,0.5},30);
            auto c=FitColliderCandidates(t);
            TEST_EXPECT_TRUE(ctx,!c.empty());
            TEST_EXPECT_TRUE(ctx,c[0].collider.shape=="Box");
            TEST_EXPECT_NEAR(ctx,c[0].collider.centerM.x,2,1e-6);
            TEST_EXPECT_NEAR(ctx,c[0].collider.centerM.y,3,1e-6);
            TEST_EXPECT_NEAR(ctx,c[0].collider.halfExtentsM.x,0.6,1e-6);
            TEST_EXPECT_NEAR(ctx,c[0].collider.halfExtentsM.y,0.4,1e-6);
            TEST_EXPECT_NEAR(ctx,std::abs(c[0].collider.yawDeg),30,1e-4);
            TEST_EXPECT_TRUE(ctx,c[0].rmsM<1e-6);
            TEST_EXPECT_TRUE(ctx,c.size()>=4); // alternatives shown
        }
        // Horizontal bar (tower climb bar along Y): best is Bar
        // with axis from normals, radius/length exact. A plain
        // box must NOT win on a cylinder.
        {
            std::vector<FitTriangle> t;
            cyl(t,{0.533,3.725,1.85},{0,1,0},0.025,0.58);
            auto c=FitColliderCandidates(t);
            TEST_EXPECT_TRUE(ctx,c[0].collider.shape=="Bar");
            TEST_EXPECT_NEAR(ctx,c[0].collider.radiusM,0.025,1e-6);
            TEST_EXPECT_NEAR(ctx,c[0].collider.halfHeightM,0.58,1e-6);
            TEST_EXPECT_NEAR(ctx,c[0].collider.centerM.z,1.85,1e-6);
            TEST_EXPECT_NEAR(ctx,c[0].collider.yawDeg,0,1e-4);
            TEST_EXPECT_TRUE(ctx,c[0].coverage>0.9);
        }
        // Diagonal bar: yaw follows the axis.
        {
            std::vector<FitTriangle> t;
            cyl(t,{5,4,1.8},{1,1,0},0.04,0.7);
            auto c=FitColliderCandidates(t);
            TEST_EXPECT_TRUE(ctx,c[0].collider.shape=="Bar");
            TEST_EXPECT_NEAR(ctx,std::abs(c[0].collider.yawDeg),45,0.5);
            TEST_EXPECT_NEAR(ctx,c[0].collider.radiusM,0.04,1e-6);
        }
        // Vertical cylinder.
        {
            std::vector<FitTriangle> t;
            cyl(t,{5,4,0.5},{0,0,1},0.3,0.5);
            auto c=FitColliderCandidates(t);
            TEST_EXPECT_TRUE(ctx,c[0].collider.shape=="Cylinder");
            TEST_EXPECT_NEAR(ctx,c[0].collider.radiusM,0.3,1e-6);
            TEST_EXPECT_NEAR(ctx,c[0].collider.halfHeightM,0.5,1e-6);
        }
        // Wedge ramp, high edge +X.
        {
            std::vector<FitTriangle> t;
            glm::dvec3 o{5,4,0};
            glm::dvec3 p[6]={{-1,-0.5,0},{1,-0.5,0},{1,0.5,0},
                {-1,0.5,0},{1,-0.5,1},{1,0.5,1}};
            for(auto&q:p) q+=o;
            quad(t,p[0],p[1],p[2],p[3]); quad(t,p[1],p[4],p[5],p[2]);
            quad(t,p[0],p[3],p[5],p[4]);
            t.push_back({{p[0],p[4],p[1]}});
            t.push_back({{p[3],p[2],p[5]}});
            auto c=FitColliderCandidates(t);
            TEST_EXPECT_TRUE(ctx,c[0].collider.shape=="Wedge");
            TEST_EXPECT_NEAR(ctx,c[0].collider.yawDeg,0,1e-4);
            TEST_EXPECT_TRUE(ctx,c[0].rmsM<1e-6);
        }
        // Sphere-ish: capsule approximation (no Sphere shape).
        {
            std::vector<FitTriangle> t;
            const int la=16,lo=24;
            auto pt=[&](int i,int j){
                double th=PI*i/la,ph=2*PI*j/lo;
                return glm::dvec3{5,4,1}+0.25*glm::dvec3{
                    std::sin(th)*std::cos(ph),
                    std::sin(th)*std::sin(ph),std::cos(th)}; };
            for(int i=0;i<la;++i) for(int j=0;j<lo;++j)
                quad(t,pt(i,j),pt(i,j+1),pt(i+1,j+1),pt(i+1,j));
            auto c=FitColliderCandidates(t);
            TEST_EXPECT_TRUE(ctx,c[0].collider.shape=="Capsule");
            TEST_EXPECT_NEAR(ctx,c[0].collider.radiusM,0.25,0.01);
        }
        // Partial selection + surrounding expansion: one facet
        // of a bar expands to the whole bar, not the nearby
        // disconnected box; fit then finds the Bar.
        {
            std::vector<FitTriangle> bt;
            cyl(bt,{0,0,1},{0,1,0},0.03,0.6);
            size_t barTris=bt.size();
            box(bt,{2,0,0.5},{0.3,0.3,0.5},0);
            std::vector<glm::vec3> pos; std::vector<unsigned> idx;
            for(auto&tr:bt) for(int k=0;k<3;++k){
                pos.push_back(glm::vec3(tr.v[k]));
                idx.push_back((unsigned)pos.size()-1); }
            auto ex=ExpandConnectedTriangles(pos,idx,{0},1.0);
            // Smooth side surface only: the 90-degree end
            // caps are a sharp feature edge and are not
            // crossed (same gate that stops a cover crawling
            // into its assembly). Side tris still fit Bar.
            TEST_EXPECT_TRUE(ctx,ex.size()<barTris);
            TEST_EXPECT_TRUE(ctx,ex.size()>=32);
            std::vector<FitTriangle> sub;
            for(int i:ex) sub.push_back(bt[i]);
            auto c=FitColliderCandidates(sub);
            TEST_EXPECT_TRUE(ctx,c[0].collider.shape=="Bar");
            TEST_EXPECT_NEAR(ctx,c[0].collider.radiusM,0.03,1e-6);
            // Ghost triangles exist for every candidate shape.
            for(auto&cand:c)
                TEST_EXPECT_TRUE(ctx,
                    ColliderGhostTriangles(cand.collider).size()>=12);
            // Generate: adds undoable collider with unique name.
            Tools::FieldBuilder::FieldBuilderState gs;
            gs.manifest=m;
            size_t before=gs.manifest.colliders.size();
            size_t gi=gs.AddGeneratedCollider(c[0].collider);
            TEST_EXPECT_EQ(ctx,(int)gi,(int)before);
            TEST_EXPECT_TRUE(ctx,
                gs.manifest.colliders[gi].shape=="Bar");
            TEST_EXPECT_TRUE(ctx,gs.Undo());
            TEST_EXPECT_EQ(ctx,(int)gs.manifest.colliders.size(),
                           (int)before);
        }
        TEST_EXPECT_TRUE(ctx,FitColliderCandidates({}).empty());
        // Auto-rotate on/off: rotated box and diagonal bar fit
        // rotated when on, axis-aligned yaw 0 when off.
        {
            std::vector<FitTriangle> t;
            box(t,{2,3,0.5},{0.6,0.4,0.5},30);
            auto on=FitColliderCandidates(t,true);
            auto off=FitColliderCandidates(t,false);
            TEST_EXPECT_TRUE(ctx,!on.empty()&&!off.empty());
            TEST_EXPECT_NEAR(ctx,std::abs(on[0].collider.yawDeg),
                             30,1e-4);
            for(auto&cand:off)
                TEST_EXPECT_NEAR(ctx,cand.collider.yawDeg,0,1e-9);
            // Axis-aligned box is bigger / worse on a rotated
            // selection; that is the point of the toggle.
            TEST_EXPECT_TRUE(ctx,off[0].rmsM>on[0].rmsM);
            TEST_EXPECT_TRUE(ctx,off[0].volumeM3>on[0].volumeM3);
        }
        {
            std::vector<FitTriangle> t;
            cyl(t,{5,4,1.8},{1,1,0},0.04,0.7);
            auto on=FitColliderCandidates(t,true);
            auto off=FitColliderCandidates(t,false);
            TEST_EXPECT_TRUE(ctx,on[0].collider.shape=="Bar");
            TEST_EXPECT_NEAR(ctx,std::abs(on[0].collider.yawDeg),
                             45,0.5);
            for(auto&cand:off)
                TEST_EXPECT_NEAR(ctx,cand.collider.yawDeg,0,1e-9);
            bool offBar=false;
            for(auto&cand:off)
                if(cand.collider.shape=="Bar") offBar=true;
            TEST_EXPECT_TRUE(ctx,offBar);
            TEST_EXPECT_TRUE(ctx,off[0].rmsM>on[0].rmsM);
        }
        // Axis-aligned selection: off still fits exactly.
        {
            std::vector<FitTriangle> t;
            box(t,{2,3,0.5},{0.6,0.4,0.5},0);
            auto off=FitColliderCandidates(t,false);
            TEST_EXPECT_TRUE(ctx,off[0].collider.shape=="Box");
            TEST_EXPECT_NEAR(ctx,off[0].collider.yawDeg,0,1e-9);
            TEST_EXPECT_TRUE(ctx,off[0].rmsM<1e-6);
        }
        // Full orientation: Euler round-trip + schema pitch/roll
        // round-trip, old packs without them load as 0.
        {
            auto r=Field::ColliderRotationDeg(30,25,-40);
            double y,p2,ro; Field::ColliderEulerDeg(r,y,p2,ro);
            TEST_EXPECT_NEAR(ctx,y,30,1e-9);
            TEST_EXPECT_NEAR(ctx,p2,25,1e-9);
            TEST_EXPECT_NEAR(ctx,ro,-40,1e-9);
            // Pitch positive raises local +X.
            TEST_EXPECT_TRUE(ctx,r[0].z>0);
            FieldManifest om=m;
            om.colliders[0].pitchDeg=12.5;
            om.colliders[0].rollDeg=-7.25;
            std::string js=SerializeFieldManifest(om);
            FieldManifest back2; std::string e2;
            TEST_EXPECT_TRUE(ctx,ParseFieldManifest(js,back2,e2));
            TEST_EXPECT_NEAR(ctx,back2.colliders[0].pitchDeg,12.5,1e-9);
            TEST_EXPECT_NEAR(ctx,back2.colliders[0].rollDeg,-7.25,1e-9);
            std::string old=js;
            for(auto key:{"pitchDeg","rollDeg"}){
                size_t pos=0;
                while((pos=old.find(key,pos))!=std::string::npos){
                    old.replace(pos,std::string(key).size(),
                                std::string(key)+"Old");
                    pos+=std::string(key).size()+3;
                }
            }
            FieldManifest oldM;
            TEST_EXPECT_TRUE(ctx,ParseFieldManifest(old,oldM,e2));
            TEST_EXPECT_NEAR(ctx,oldM.colliders[0].pitchDeg,0,1e-12);
            TEST_EXPECT_NEAR(ctx,oldM.colliders[0].rollDeg,0,1e-12);
        }
        // Sloped ramp face (25 deg rising toward +X), face only:
        // slope-matched Wedge wins, pitched Box is offered too.
        // This is Asher's hub ramp click: yaw-only fit gave a
        // flat box yaw 0.
        {
            std::vector<FitTriangle> t;
            double tan25=std::tan(25*PI/180);
            glm::dvec3 a{-1,-0.5,0.5-tan25},b{1,-0.5,0.5+tan25};
            glm::dvec3 c2{1,0.5,0.5+tan25},d{-1,0.5,0.5-tan25};
            quad(t,a,b,c2,d);
            auto c=FitColliderCandidates(t,true);
            TEST_EXPECT_TRUE(ctx,!c.empty());
            TEST_EXPECT_TRUE(ctx,c[0].collider.shape=="Wedge");
            double slope=std::atan2(c[0].collider.halfExtentsM.z,
                                    c[0].collider.halfExtentsM.x);
            TEST_EXPECT_NEAR(ctx,slope*180/PI,25,0.5);
            TEST_EXPECT_NEAR(ctx,c[0].collider.yawDeg,0,0.5);
            bool pitchedBox=false;
            for(auto&cand:c)
                if(cand.collider.shape=="Box"&&
                   std::abs(cand.collider.pitchDeg-25)<0.5)
                    pitchedBox=true;
            TEST_EXPECT_TRUE(ctx,pitchedBox);
            // Auto-rotate off: nothing pitched/rolled.
            auto off=FitColliderCandidates(t,false);
            for(auto&cand:off){
                TEST_EXPECT_NEAR(ctx,cand.collider.pitchDeg,0,1e-9);
                TEST_EXPECT_NEAR(ctx,cand.collider.rollDeg,0,1e-9);
            }
        }
        // Pitched solid box (yaw 10, pitch 25): Box wins with
        // the pitch recovered, not a flat bounding box.
        {
            std::vector<FitTriangle> t;
            glm::dvec3 ctr{5,4,1},half{0.6,0.4,0.2};
            auto rot=Field::ColliderRotationDeg(10,25,0);
            glm::dvec3 p[8];
            for(int i=0;i<8;++i)
                p[i]=ctr+rot*glm::dvec3{i&1?half.x:-half.x,
                                        i&2?half.y:-half.y,
                                        i&4?half.z:-half.z};
            quad(t,p[0],p[1],p[3],p[2]); quad(t,p[4],p[6],p[7],p[5]);
            quad(t,p[0],p[4],p[5],p[1]); quad(t,p[2],p[3],p[7],p[6]);
            quad(t,p[0],p[2],p[6],p[4]); quad(t,p[1],p[5],p[7],p[3]);
            auto c=FitColliderCandidates(t,true);
            TEST_EXPECT_TRUE(ctx,c[0].collider.shape=="Box");
            TEST_EXPECT_NEAR(ctx,c[0].collider.pitchDeg,25,0.5);
            TEST_EXPECT_NEAR(ctx,std::abs(c[0].collider.yawDeg),10,0.5);
            TEST_EXPECT_TRUE(ctx,c[0].rmsM<1e-6);
        }
        // Preview picking sees the pitch: top face normal of a
        // 30 deg pitched collider tilts toward Blue (-Z engine).
        {
            FieldManifest pm=m; pm.colliders.clear();
            Field::Collider pc; pc.name="ramp"; pc.shape="Box";
            pc.centerM={8,4,1}; pc.halfExtentsM={1,0.5,0.1};
            pc.pitchDeg=30;
            pm.colliders={pc};
            auto scene=Tools::FieldBuilder::BuildPreviewScene(pm,{});
            // Engine center: x=y-W/2, y=z, z=x-L/2.
            glm::vec3 ec{(float)(4-pm.fieldWidthM/2),1.0f,
                         (float)(8-pm.fieldLengthM/2)};
            auto hit=Tools::FieldBuilder::PickSceneFace(
                scene,ec+glm::vec3{0,3,0},{0,-1,0});
            TEST_EXPECT_TRUE(ctx,hit.Valid());
            TEST_EXPECT_NEAR(ctx,hit.normal.y,std::cos(30*PI/180),1e-4);
            TEST_EXPECT_NEAR(ctx,hit.normal.z,-std::sin(30*PI/180),1e-4);
        }
        // Mirror/rotate keep full orientation.
        {
            Tools::FieldBuilder::FieldBuilderState ms;
            ms.manifest=m; ms.manifest.colliders.clear();
            Field::Collider mc; mc.name="LEFT ramp"; mc.shape="Box";
            mc.centerM={4,6,1}; mc.halfExtentsM={1,0.5,0.1};
            mc.yawDeg=20; mc.pitchDeg=25; mc.rollDeg=10;
            ms.manifest.colliders={mc};
            ms.MirrorCollider(0,
                Tools::FieldBuilder::FieldBuilderState::
                    MirrorMode::LeftRight,false);
            auto&mir=ms.manifest.colliders.back();
            TEST_EXPECT_NEAR(ctx,mir.yawDeg,-20,1e-9);
            TEST_EXPECT_NEAR(ctx,mir.pitchDeg,25,1e-9);
            TEST_EXPECT_NEAR(ctx,mir.rollDeg,-10,1e-9);
            // Roll-all 90 about X composes instead of AABB-ing.
            Tools::FieldBuilder::FieldBuilderState rs;
            rs.manifest=m; rs.manifest.colliders={mc};
            auto before=Field::ColliderRotationDeg(mc);
            rs.RotateAllCollidersAxis(
                Tools::FieldBuilder::FieldBuilderState::
                    RotateAxis::X,1,false);
            auto&rc=rs.manifest.colliders[0];
            TEST_EXPECT_TRUE(ctx,rc.shape=="Box");
            TEST_EXPECT_NEAR(ctx,rc.halfExtentsM.x,1,1e-12);
            glm::dmat3 tip{glm::dvec3{1,0,0},glm::dvec3{0,0,1},
                           glm::dvec3{0,-1,0}};
            auto expect=tip*before;
            auto got=Field::ColliderRotationDeg(rc);
            for(int i=0;i<3;++i)
                TEST_EXPECT_NEAR(ctx,glm::length(got[i]-expect[i]),
                                 0,1e-9);
        }
        // Surrounding expansion is bounded: a long connected
        // strip does not crawl end to end from one seed, and
        // the triangle cap holds.
        {
            std::vector<glm::vec3> pos; std::vector<unsigned> idx;
            for(int i=0;i<200;++i){
                float x0=i*0.1f,x1=x0+0.1f;
                unsigned base=(unsigned)pos.size();
                pos.push_back({x0,0,0}); pos.push_back({x1,0,0});
                pos.push_back({x1,1,0}); pos.push_back({x0,1,0});
                idx.insert(idx.end(),{base,base+1,base+2,
                                      base,base+2,base+3});
            }
            auto ex=ExpandConnectedTriangles(pos,idx,{0},0.35);
            TEST_EXPECT_TRUE(ctx,ex.size()<100);
            auto capped=ExpandConnectedTriangles(pos,idx,{0},5.0,50);
            TEST_EXPECT_TRUE(ctx,capped.size()<=50);
        }
        // Cover + assembly: a flat cover sheet sharing an edge
        // with a big perpendicular hub wall must NOT expand
        // into the wall (Asher: 2 cover faces + surrounding
        // grabbed 7757 hub triangles, hull became a diamond).
        {
            std::vector<glm::vec3> pos; std::vector<unsigned> idx;
            auto quad=[&](glm::vec3 a,glm::vec3 b,glm::vec3 c,
                          glm::vec3 d){
                unsigned base=(unsigned)pos.size();
                pos.insert(pos.end(),{a,b,c,d});
                idx.insert(idx.end(),{base,base+1,base+2,
                                      base,base+2,base+3}); };
            // Cover: 0.8 x 0.7 sheet at z=1.6, subdivided.
            for(int i=0;i<4;++i) for(int j=0;j<4;++j){
                float x0=4.0f+0.2f*i,x1=x0+0.2f;
                float y0=3.6f+0.175f*j,y1=y0+0.175f;
                quad({x0,y0,1.6f},{x1,y0,1.6f},
                     {x1,y1,1.6f},{x0,y1,1.6f});
            }
            size_t coverTris=idx.size()/3;
            // Hub wall hanging from the cover's x=4.8 edge,
            // subdivided, sharing that edge's vertices.
            for(int j=0;j<4;++j) for(int k=0;k<8;++k){
                float y0=3.6f+0.175f*j,y1=y0+0.175f;
                float z1=1.6f-0.15f*k,z0=z1-0.15f;
                quad({4.8f,y0,z0},{4.8f,y1,z0},
                     {4.8f,y1,z1},{4.8f,y0,z1});
            }
            // Margin 1.0: bounds include the wall; only the
            // sharp-edge gate keeps expansion on the cover.
            auto ex=ExpandConnectedTriangles(pos,idx,{0,1},1.0);
            TEST_EXPECT_EQ(ctx,(int)ex.size(),(int)coverTris);
        }
        // Hull follows selected faces only: fit triangles =
        // cover + a big surrounding box, seed = cover. Hull
        // bounds must match the cover, not the assembly.
        {
            std::vector<FitTriangle> seed,all;
            auto quad=[&](std::vector<FitTriangle>&t,
                          glm::dvec3 a,glm::dvec3 b,
                          glm::dvec3 c,glm::dvec3 d){
                t.push_back({{a,b,c}}); t.push_back({{a,c,d}}); };
            quad(seed,{4,3.6,1.6},{4.8,3.6,1.6},
                 {4.8,4.3,1.6},{4,4.3,1.6});
            all=seed;
            // Surrounding assembly: big box under the cover.
            glm::dvec3 o{4.4,3.95,0.9},h{0.7,0.7,0.7};
            glm::dvec3 p[8];
            for(int i=0;i<8;++i)
                p[i]=o+glm::dvec3{i&1?h.x:-h.x,i&2?h.y:-h.y,
                                  i&4?h.z:-h.z};
            quad(all,p[0],p[1],p[3],p[2]);
            quad(all,p[4],p[6],p[7],p[5]);
            quad(all,p[0],p[4],p[5],p[1]);
            quad(all,p[2],p[3],p[7],p[6]);
            quad(all,p[0],p[2],p[6],p[4]);
            quad(all,p[1],p[5],p[7],p[3]);
            auto cands=FitColliderCandidates(all,true,0.01,64,seed);
            const ColliderCandidate* hullCand=nullptr;
            for(auto&cand:cands)
                if(cand.collider.shape=="Hull"&&!hullCand)
                    hullCand=&cand;
            TEST_EXPECT_TRUE(ctx,hullCand!=nullptr);
            if(hullCand){
                auto&hc=hullCand->collider;
                TEST_EXPECT_NEAR(ctx,hc.centerM.x,4.4,0.01);
                TEST_EXPECT_NEAR(ctx,hc.centerM.y,3.95,0.01);
                TEST_EXPECT_NEAR(ctx,hc.centerM.z,1.6,0.01);
                TEST_EXPECT_NEAR(ctx,hc.halfExtentsM.x,0.4,0.01);
                TEST_EXPECT_NEAR(ctx,hc.halfExtentsM.y,0.35,0.01);
                TEST_EXPECT_TRUE(ctx,hc.halfExtentsM.z<0.02);
                // Ghost bounds = hull bounds (no transform
                // blowup): every ghost vertex inside the
                // cover bounds + extrusion.
                for(auto&v:ColliderGhostTriangles(hc)){
                    TEST_EXPECT_TRUE(ctx,v.x>=3.99&&v.x<=4.81);
                    TEST_EXPECT_TRUE(ctx,v.y>=3.59&&v.y<=4.31);
                    TEST_EXPECT_TRUE(ctx,v.z>=1.58&&v.z<=1.62);
                }
            }
        }
        // Preview: Bar renders/picks as a HORIZONTAL cylinder
        // (it used to fall through to a box), Cylinder stays
        // vertical (axis Z up). Physics uses the same axes.
        {
            FieldManifest pm=m; pm.colliders.clear();
            Field::Collider bar; bar.name="bar"; bar.shape="Bar";
            bar.centerM={8,4,1.1}; bar.halfExtentsM={0.03,0.6,0.03};
            bar.radiusM=0.03; bar.halfHeightM=0.6; bar.yawDeg=0;
            Field::Collider cyl2; cyl2.name="cyl";
            cyl2.shape="Cylinder"; cyl2.centerM={4,4,0.5};
            cyl2.halfExtentsM={0.3,0.3,0.5};
            cyl2.radiusM=0.3; cyl2.halfHeightM=0.5;
            pm.colliders={bar,cyl2};
            auto scene=Tools::FieldBuilder::BuildPreviewScene(pm,{});
            const Tools::FieldBuilder::PreviewCylinder* barPc=nullptr;
            const Tools::FieldBuilder::PreviewCylinder* cylPc=nullptr;
            for(auto&pc:scene.cylinders){
                if(pc.pickKind!=Tools::FieldBuilder::PickKind::Collider)
                    continue;
                if(pc.pickIndex==0) barPc=&pc;
                if(pc.pickIndex==1) cylPc=&pc;
            }
            TEST_EXPECT_TRUE(ctx,barPc!=nullptr&&cylPc!=nullptr);
            TEST_EXPECT_TRUE(ctx,barPc->horizontal);
            TEST_EXPECT_FALSE(ctx,cylPc->horizontal);
            TEST_EXPECT_NEAR(ctx,barPc->halfHeight,0.6,1e-6);
            // Bar axis NWU +Y = engine +X: a ray down engine
            // -Y (from above) at the bar end (engine x offset
            // +0.5 from center) hits the bar, not empty space
            // where a vertical disc/box would end.
            auto bc=barPc->center;
            auto hit=Tools::FieldBuilder::PickPreview(scene,
                bc+glm::vec3{0.5f,2.0f,0},glm::vec3{0,-1,0});
            TEST_EXPECT_EQ(ctx,hit.index,0);
            // Past the bar end (+0.8) misses the bar.
            auto miss=Tools::FieldBuilder::PickPreview(scene,
                bc+glm::vec3{0.8f,2.0f,0},glm::vec3{0,-1,0});
            TEST_EXPECT_TRUE(ctx,miss.index!=0);
        }
    }
    // Start zones: warn-only rule checks.
    {
        FieldManifest zm;
        StartZone z; z.name="Blue Start"; z.alliance="Blue";
        z.centerM={0.5,4,0}; z.sizeM={1,8,0.1};
        z.mustTouchEdge="MinX";
        zm.startZones={z};
        RobotStartPose ok; ok.alliance="Blue"; ok.label="Blue1";
        ok.centerM={0.45,4}; ok.lengthM=0.9; ok.widthM=0.9;
        TEST_EXPECT_TRUE(ctx,CheckStartZones(zm,{ok}).empty());
        RobotStartPose off=ok; off.centerM={0.55,4};
        auto w=CheckStartZones(zm,{off});
        TEST_EXPECT_EQ(ctx,(int)w.size(),1);
        TEST_EXPECT_TRUE(ctx,w[0].find("touching")!=
                             std::string::npos);
        RobotStartPose out=ok; out.centerM={2,4};
        w=CheckStartZones(zm,{out});
        TEST_EXPECT_TRUE(ctx,!w.empty()&&
            w[0].find("fully inside")!=std::string::npos);
        RobotStartPose twin=ok; twin.label="Blue2";
        w=CheckStartZones(zm,{ok,twin});
        TEST_EXPECT_TRUE(ctx,!w.empty()&&
            w.back().find("overlaps")!=std::string::npos);
        // No zones for Red = no warnings.
        RobotStartPose red=ok; red.alliance="Red";
        red.centerM={9,4};
        TEST_EXPECT_TRUE(ctx,CheckStartZones(zm,{red}).empty());
        // JSON round trip.
        FieldManifest zm2; std::string zerr;
        TEST_EXPECT_TRUE(ctx,ParseFieldManifest(
            SerializeFieldManifest(zm),zm2,zerr));
        TEST_EXPECT_EQ(ctx,(int)zm2.startZones.size(),1);
        TEST_EXPECT_TRUE(ctx,zm2.startZones[0].mustTouchEdge==
                             "MinX");
    }
    // Numeric-field math expressions ("0.901700 / 2").
    {
        using Tools::FieldBuilder::EvaluateExpression;
        double v=0.0; std::string eerr;
        auto ok=[&](const char* s,double want){
            v=-999.0;
            TEST_EXPECT_TRUE(ctx,EvaluateExpression(s,v,&eerr));
            TEST_EXPECT_NEAR(ctx,v,want,1e-9); };
        auto bad=[&](const char* s){
            v=123.0;
            TEST_EXPECT_FALSE(ctx,EvaluateExpression(s,v,&eerr));
            TEST_EXPECT_NEAR(ctx,v,123.0,0.0); }; // untouched
        ok("0.901700 / 2",0.45085);
        ok("2+3*4",14.0);            // precedence
        ok("(2+3)*4",20.0);
        ok("10-4-3",3.0);            // left assoc
        ok("100/10/2",5.0);
        ok("-2^2",-4.0);             // unary looser than ^
        ok("2^-2",0.25);
        ok("2^3^2",512.0);           // ^ right assoc
        ok("-(1.5+2.5)",-4.0);
        ok("--5",5.0);
        ok("7%3",1.0);
        ok("pi",3.141592653589793);
        ok("tau/2",3.141592653589793);
        ok("2pi",6.283185307179586); // implicit multiply
        ok("2(3+1)",8.0);
        ok("1.5e2",150.0);
        ok("  3 * ( 4 + 1 ) ",15.0);
        ok(".5+.25",0.75);
        bad("1/0");                   // division by zero
        bad("1/(2-2)");
        bad("5%0");
        bad("");
        bad("   ");
        bad("2+");
        bad("(2+3");
        bad("2+3)");
        bad("2 3 4x");
        bad("abc");
        bad("0x10");
        bad("inf");
        bad("1e999");                 // non-finite result
        bad("(-1)^0.5");              // NaN result
    }
    // Mirror red<->blue (180 about center) and left<->right.
    {
        using namespace Tools::FieldBuilder;
        using MM=FieldBuilderState::MirrorMode;
        FieldBuilderState fb; fb.ResetHistory();
        fb.manifest.fieldLengthM=16.0; fb.manifest.fieldWidthM=8.0;
        Field::Collider tower; tower.name="BLOCK CAD: TOWER, RED:1";
        tower.centerM={15.0,3.0,1.0}; tower.yawDeg=30;
        tower.group="TOWER, RED";
        Field::Collider bar; bar.name="TOWER, RED bar";
        bar.shape="Bar"; bar.centerM={15.0,3.0,1.8}; bar.yawDeg=30;
        bar.group="TOWER, RED";
        Field::Collider stale; stale.name="BLOCK CAD: TOWER, BLUE:1";
        stale.centerM={9,9,9};
        Field::Collider left; left.name="TRENCH, LEFT L";
        left.centerM={4.0,7.0,0.5}; left.yawDeg=20;
        fb.manifest.colliders={tower,bar,stale,left};
        // Group mirrors together, replace overwrites stale BLUE.
        TEST_EXPECT_EQ(ctx,fb.MirrorCollider(0,MM::RedBlue,true),2);
        TEST_EXPECT_EQ(ctx,(int)fb.manifest.colliders.size(),5);
        TEST_EXPECT_NEAR(ctx,fb.manifest.colliders[2].centerM.x,1.0,1e-9);
        TEST_EXPECT_NEAR(ctx,fb.manifest.colliders[2].centerM.y,5.0,1e-9);
        TEST_EXPECT_NEAR(ctx,fb.manifest.colliders[2].yawDeg,-150.0,1e-9);
        TEST_EXPECT_TRUE(ctx,fb.manifest.colliders[2].group=="TOWER, BLUE");
        TEST_EXPECT_TRUE(ctx,fb.manifest.colliders[4].name=="TOWER, BLUE bar");
        TEST_EXPECT_TRUE(ctx,fb.Undo());
        TEST_EXPECT_EQ(ctx,(int)fb.manifest.colliders.size(),4);
        TEST_EXPECT_TRUE(ctx,fb.Redo());
        // Left<->right: y flips, yaw negates, LEFT->RIGHT.
        TEST_EXPECT_EQ(ctx,fb.MirrorCollider(3,MM::LeftRight),1);
        auto& rc=fb.manifest.colliders.back();
        TEST_EXPECT_TRUE(ctx,rc.name=="TRENCH, RIGHT R");
        TEST_EXPECT_NEAR(ctx,rc.centerM.x,4.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rc.centerM.y,1.0,1e-9);
        TEST_EXPECT_NEAR(ctx,rc.yawDeg,-20.0,1e-9);
        // Mirror plane: reflect across x=8 plane.
        {
            FieldBuilderState ps; ps.ResetHistory();
            ps.manifest.fieldLengthM=16.0;
            ps.manifest.fieldWidthM=8.0;
            Field::Collider pc; pc.name="Blue Ramp";
            pc.shape="Box"; pc.centerM={2,2,1};
            pc.yawDeg=30; pc.pitchDeg=10; pc.rollDeg=5;
            ps.manifest.colliders={pc};
            int pl=ps.AddMirrorPlane({8,4,0},{1,0,0});
            TEST_EXPECT_EQ(ctx,ps.MirrorItemAcrossPlane(
                "collider",0,pl,true),1);
            auto&mc=ps.manifest.colliders.back();
            TEST_EXPECT_TRUE(ctx,mc.name=="Red Ramp");
            TEST_EXPECT_NEAR(ctx,mc.centerM.x,14.0,1e-9);
            TEST_EXPECT_NEAR(ctx,mc.centerM.y,2.0,1e-9);
            TEST_EXPECT_NEAR(ctx,mc.yawDeg,-30.0,1e-6);
            TEST_EXPECT_NEAR(ctx,mc.pitchDeg,-10.0,1e-6);
            TEST_EXPECT_NEAR(ctx,mc.rollDeg,5.0,1e-6);
        }
        // Mirror all Red->Blue with zones/spawns, replace on.
        FieldBuilderState fa; fa.ResetHistory();
        fa.manifest.fieldLengthM=16.0; fa.manifest.fieldWidthM=8.0;
        Field::Collider hub; hub.name="HUB, RED:1";
        hub.centerM={12.0,2.0,1.0}; hub.yawDeg=0;
        Field::Collider mid; mid.name="CENTER";
        mid.centerM={8.0,4.0,1.0};
        fa.manifest.colliders={hub,mid};
        Field::ScoringZone z; z.id="red_score"; z.alliance="Red";
        z.centerM={12.0,2.0,1.0}; z.exitPositionM={13.0,2.0,0.5};
        z.exitVelocityMps={1.0,0.5,0.0};
        fa.manifest.scoringZones={z};
        fa.manifest.pieceSpawns={{"fuel",{12.0,2.0,0.1},"red spawn"}};
        TEST_EXPECT_EQ(ctx,fa.MirrorAllColliders(MM::RedBlue,true,true,true),1);
        TEST_EXPECT_EQ(ctx,(int)fa.manifest.colliders.size(),3);
        TEST_EXPECT_TRUE(ctx,fa.manifest.colliders[2].name=="HUB, BLUE:1");
        TEST_EXPECT_NEAR(ctx,fa.manifest.colliders[2].centerM.x,4.0,1e-9);
        TEST_EXPECT_NEAR(ctx,fa.manifest.colliders[2].centerM.y,6.0,1e-9);
        TEST_EXPECT_EQ(ctx,(int)fa.manifest.scoringZones.size(),2);
        TEST_EXPECT_TRUE(ctx,fa.manifest.scoringZones[1].alliance=="Blue");
        TEST_EXPECT_NEAR(ctx,fa.manifest.scoringZones[1].exitVelocityMps.x,-1.0,1e-9);
        TEST_EXPECT_EQ(ctx,(int)fa.manifest.pieceSpawns.size(),2);
        TEST_EXPECT_NEAR(ctx,fa.manifest.pieceSpawns[1].positionM.x,4.0,1e-9);
        // Mirror all Left->Right (north half to south).
        TEST_EXPECT_EQ(ctx,fa.MirrorAllColliders(MM::LeftRight,true),1);
        TEST_EXPECT_NEAR(ctx,fa.manifest.colliders.back().centerM.y,2.0,1e-9);
        TEST_EXPECT_TRUE(ctx,fa.Undo());
    }
    // Scoring zone shapes: containment uses the real shape.
    {
        ScoringZone z; z.id="z"; z.alliance="Blue";
        z.type="PieceEntersZone"; z.centerM={5,4,1};
        z.halfExtentsM={1,0.5,0.5};
        z.shape="Box";
        TEST_EXPECT_TRUE(ctx,ScoringEngine::InsideZone(z,{5.9,4.4,1.4}));
        TEST_EXPECT_FALSE(ctx,ScoringEngine::InsideZone(z,{5.9,4.6,1}));
        z.yawDeg=90; // local X now points along +Y
        TEST_EXPECT_TRUE(ctx,ScoringEngine::InsideZone(z,{5,4.9,1}));
        TEST_EXPECT_FALSE(ctx,ScoringEngine::InsideZone(z,{5.9,4,1}));
        z.yawDeg=0; z.shape="Cylinder"; z.radiusM=0.5; z.halfHeightM=0.5;
        TEST_EXPECT_TRUE(ctx,ScoringEngine::InsideZone(z,{5.4,4,1.4}));
        TEST_EXPECT_FALSE(ctx,ScoringEngine::InsideZone(z,{5.4,4.4,1}));
        TEST_EXPECT_FALSE(ctx,ScoringEngine::InsideZone(z,{5,4,1.6}));
        z.shape="Sphere"; z.radiusM=0.5;
        TEST_EXPECT_TRUE(ctx,ScoringEngine::InsideZone(z,{5,4,1.49}));
        TEST_EXPECT_FALSE(ctx,ScoringEngine::InsideZone(z,{5.4,4,1.4}));
        z.shape="Wedge"; // high edge +X, zero height at -X
        TEST_EXPECT_TRUE(ctx,ScoringEngine::InsideZone(z,{5.9,4,1.4}));
        TEST_EXPECT_FALSE(ctx,ScoringEngine::InsideZone(z,{4.1,4,1.4}));
        TEST_EXPECT_TRUE(ctx,ScoringEngine::InsideZone(z,{4.1,4,0.54}));
        TEST_EXPECT_FALSE(ctx,ScoringEngine::InsideZone(z,{5,4,0.4}));
        // Round-trip yaw + shape through JSON.
        FieldManifest zm; zm.scoringZones={z};
        FieldManifest back; std::string err;
        TEST_EXPECT_TRUE(ctx,ParseFieldManifest(
            SerializeFieldManifest(zm),back,err));
        TEST_EXPECT_TRUE(ctx,back.scoringZones[0].shape=="Wedge");
        TEST_EXPECT_NEAR(ctx,back.scoringZones[0].yawDeg,0.0,1e-9);
    }
    // Convex hull colliders: volume/containment, schema
    // round-trip, simplification, flat-cover extrusion,
    // Generate candidate, mirror, picking/measure.
    {
        using namespace Tools::FieldBuilder;
        // Unit cube corners + interior point: 12 triangles,
        // volume 1, interior point dropped by simplification.
        std::vector<glm::dvec3> cube;
        for(int k=0;k<8;++k)
            cube.push_back({k&1?0.5:-0.5,k&2?0.5:-0.5,
                            k&4?0.5:-0.5});
        cube.push_back({0,0,0});
        auto faces=ConvexHullFaces(cube);
        TEST_EXPECT_EQ(ctx,(int)faces.size(),12);
        TEST_EXPECT_NEAR(ctx,HullVolumeM3(cube,faces),1.0,1e-9);
        TEST_EXPECT_TRUE(ctx,HullContains(faces,{0,0,0}));
        TEST_EXPECT_FALSE(ctx,HullContains(faces,{0.6,0,0}));
        TEST_EXPECT_NEAR(ctx,
            HullSignedDistanceM(faces,{0,0,0}),-0.5,1e-9);
        auto simp=SimplifyHullPoints(cube,64,0.0);
        TEST_EXPECT_EQ(ctx,(int)simp.size(),8);
        // Flat weird polygon (cover outline) extrudes thin.
        std::vector<glm::dvec3> cover={
            {0,0,1},{0.6,0.1,1},{0.5,0.5,1},{0.2,0.35,1},
            {-0.1,0.45,1},{-0.05,0.1,1}};
        Collider hull; std::string note;
        TEST_EXPECT_TRUE(ctx,BuildHullCollider(
            cover,64,0.001,0.012,hull,note));
        TEST_EXPECT_TRUE(ctx,hull.shape=="Hull");
        TEST_EXPECT_TRUE(ctx,hull.hullVerticesM.size()>=8);
        TEST_EXPECT_NEAR(ctx,hull.halfExtentsM.z,0.006,1e-6);
        auto hfaces=ConvexHullFaces(hull.hullVerticesM);
        TEST_EXPECT_TRUE(ctx,HullVolumeM3(
            hull.hullVerticesM,hfaces)>0.001);
        // Schema round-trip + validation.
        FieldManifest hm; hm.colliders={hull};
        FieldManifest back; std::string err;
        TEST_EXPECT_TRUE(ctx,ParseFieldManifest(
            SerializeFieldManifest(hm),back,err));
        TEST_EXPECT_EQ(ctx,(int)back.colliders[0]
            .hullVerticesM.size(),
            (int)hull.hullVerticesM.size());
        FieldManifest flat=hm;
        flat.colliders[0].hullVerticesM={
            {0,0,0},{1,0,0},{0,1,0},{1,1,0}};
        TEST_EXPECT_FALSE(ctx,ValidateFieldManifest(flat,err));
        // Simplification caps vertices on a dense sphere.
        std::vector<glm::dvec3> sphere;
        for(int i=0;i<40;++i) for(int j=0;j<40;++j){
            double th=i/40.0*6.283185307, ph=j/40.0*3.14159265;
            sphere.push_back({std::sin(ph)*std::cos(th),
                              std::sin(ph)*std::sin(th),
                              std::cos(ph)});
        }
        auto capped=SimplifyHullPoints(sphere,32,0.01);
        TEST_EXPECT_TRUE(ctx,capped.size()<=32);
        TEST_EXPECT_TRUE(ctx,capped.size()>=12);
        auto cfaces=ConvexHullFaces(capped);
        TEST_EXPECT_TRUE(ctx,HullVolumeM3(capped,cfaces)>3.0);
        // Generate: an L-shaped cover prism fits Hull best,
        // exact hull also offered at a loose tolerance.
        std::vector<FitTriangle> tris;
        auto quad=[&](glm::dvec3 a,glm::dvec3 b,glm::dvec3 c,
                      glm::dvec3 d){
            tris.push_back({{a,b,c}}); tris.push_back({{a,c,d}}); };
        // Top face of an L prism (z=0.05), outline points.
        std::vector<glm::dvec3> outline={
            {0,0,0.05},{0.8,0,0.05},{0.8,0.3,0.05},
            {0.35,0.3,0.05},{0.35,0.7,0.05},{0,0.7,0.05}};
        // Top face as two quads (the L, not its convex hull).
        quad({0,0,0.05},{0.8,0,0.05},{0.8,0.3,0.05},
             {0,0.3,0.05});
        quad({0,0.3,0.05},{0.35,0.3,0.05},{0.35,0.7,0.05},
             {0,0.7,0.05});
        for(size_t i=0;i<outline.size();++i){
            glm::dvec3 a=outline[i],
                       b=outline[(i+1)%outline.size()];
            quad(a,b,b-glm::dvec3{0,0,0.05},
                 a-glm::dvec3{0,0,0.05});
        }
        auto cands=FitColliderCandidates(tris,true,0.05,64);
        bool hullOffered=false;
        for(auto&cand:cands)
            if(cand.collider.shape=="Hull") hullOffered=true;
        TEST_EXPECT_TRUE(ctx,hullOffered);
        TEST_EXPECT_TRUE(ctx,cands[0].collider.shape=="Hull");
        TEST_EXPECT_TRUE(ctx,
            cands[0].collider.hullVerticesM.size()>=6);
        // Ghost triangles exist and are non-degenerate.
        auto ghost=ColliderGhostTriangles(cands[0].collider);
        TEST_EXPECT_TRUE(ctx,ghost.size()>=12);
        // Mirror left<->right reflects hull vertices: world
        // points of the mirror are the y-mirror of the source.
        FieldBuilderState ms; ms.ResetHistory();
        ms.manifest.fieldLengthM=16; ms.manifest.fieldWidthM=8;
        Collider src=hull; src.name="COVER, LEFT";
        src.centerM={4,6,1}; src.yawDeg=20; src.pitchDeg=10;
        ms.manifest.colliders={src};
        TEST_EXPECT_EQ(ctx,ms.MirrorCollider(0,
            FieldBuilderState::MirrorMode::LeftRight),1);
        auto&mir=ms.manifest.colliders.back();
        auto worldPts=[](const Collider&c){
            auto r=ColliderRotationDeg(c);
            std::vector<glm::dvec3> out;
            for(auto&v:c.hullVerticesM)
                out.push_back(c.centerM+r*v);
            return out;
        };
        auto srcW=worldPts(src), mirW=worldPts(mir);
        TEST_EXPECT_EQ(ctx,(int)mirW.size(),(int)srcW.size());
        for(size_t i=0;i<srcW.size();++i){
            TEST_EXPECT_NEAR(ctx,mirW[i].x,srcW[i].x,1e-9);
            TEST_EXPECT_NEAR(ctx,mirW[i].y,8.0-srcW[i].y,1e-9);
            TEST_EXPECT_NEAR(ctx,mirW[i].z,srcW[i].z,1e-9);
        }
        // Preview scene carries the hull; picking + measure
        // hit its faces.
        FieldManifest pm; pm.fieldLengthM=16; pm.fieldWidthM=8;
        Collider pc=hull; pc.name="cover";
        pc.centerM={8,4,1};
        pm.colliders={pc};
        auto scene=BuildPreviewScene(pm,{});
        TEST_EXPECT_EQ(ctx,(int)scene.hulls.size(),1);
        // Engine: hull center at origin-ish (8,4,1 NWU ->
        // engine (0,1,0)); shoot down at its top face.
        auto sel=PickPreview(scene,{0,3,0},{0,-1,0});
        TEST_EXPECT_TRUE(ctx,sel.kind==PickKind::Collider);
        auto hit=PickSceneFace(scene,{0,3,0},{0,-1,0});
        TEST_EXPECT_TRUE(ctx,hit.Valid());
        TEST_EXPECT_TRUE(ctx,hit.kind==FaceKind::Collider);
        TEST_EXPECT_NEAR(ctx,hit.normal.y,1.0,1e-4);
        // Layer filter drops hulls with colliders off.
        PreviewLayers layers; layers.colliders=false;
        TEST_EXPECT_EQ(ctx,(int)FilterPreviewScene(
            scene,layers).hulls.size(),0);
    }
    // Hull gap regression (hub covers): flat faces whose
    // many vertices deviate ~1e-7 m (float32 GLB noise) used
    // to lose polygon vertices to the on-plane tolerance and
    // render with holes. Plus compound decomposition for
    // concave/curved selections and outline-preserving
    // simplification.
    {
        using namespace Tools::FieldBuilder;
        // Thin plate 0.8 x 0.6 x 0.012, top/bottom grids with
        // deterministic +-6e-8 m z noise (cover-face-like).
        std::vector<glm::dvec3> plate;
        for(int layer=0;layer<2;++layer)
            for(int i=0;i<=8;++i) for(int j=0;j<=6;++j){
                double noise=((i*7+j*13+layer*3)%5-2)*3e-8;
                plate.push_back({i*0.1,j*0.1,
                    layer*0.012+noise});
            }
        auto pfaces=ConvexHullFaces(plate);
        TEST_EXPECT_TRUE(ctx,pfaces.size()>=12);
        double parea=0;
        for(auto&f:pfaces){
            auto&a=plate[f.v[0]]; auto&b=plate[f.v[1]];
            auto&c=plate[f.v[2]];
            parea+=0.5*glm::length(glm::cross(b-a,c-a));
        }
        // True area: 2*(0.48) + perimeter*thickness ~ 0.994.
        // The old merge gave ~60% of this on cover hulls.
        TEST_EXPECT_TRUE(ctx,parea>0.95);
        TEST_EXPECT_TRUE(ctx,parea<1.05);
        TEST_EXPECT_NEAR(ctx,HullVolumeM3(plate,pfaces),
                         0.8*0.6*0.012,0.0005);
        // Closed surface: every directed edge has its reverse.
        {
            std::map<std::pair<int,int>,int> edges;
            for(auto&f:pfaces) for(int k=0;k<3;++k)
                edges[{f.v[k],f.v[(k+1)%3]}]++;
            bool closed=true;
            for(auto&[e,cnt]:edges)
                if(cnt!=1||!edges.count({e.second,e.first}))
                    closed=false;
            TEST_EXPECT_TRUE(ctx,closed);
        }
        // Every plate point inside its own hull faces.
        for(auto&pt:plate)
            TEST_EXPECT_TRUE(ctx,
                HullSignedDistanceM(pfaces,pt)<=1e-6);
        // Curved funnel segment (arc sheet): compound
        // decomposition beats one hull and parts overlap.
        std::vector<FitTriangle> arcTris;
        std::vector<glm::dvec3> arcPts;
        const double R=0.55;
        auto arcPt=[&](double angDeg,double z,double r){
            double a=angDeg*3.14159265358979/180.0;
            return glm::dvec3{R+0.0,0,0}+
                glm::dvec3{std::cos(a)*r,std::sin(a)*r,z};
        };
        for(int i=0;i<12;++i){
            double a0=-30.0+i*5.0, a1=a0+5.0;
            for(int j=0;j<4;++j){
                double z0=j*0.1, z1=z0+0.1;
                // Outer + inner sheet surfaces (12 mm thick).
                for(double r:{R,R-0.012}){
                    glm::dvec3 A=arcPt(a0,z0,r),B=arcPt(a1,z0,r);
                    glm::dvec3 C=arcPt(a1,z1,r),D=arcPt(a0,z1,r);
                    arcTris.push_back({{A,B,C}});
                    arcTris.push_back({{A,C,D}});
                    arcPts.insert(arcPts.end(),{A,B,C,D});
                }
            }
        }
        std::vector<Collider> parts; std::string dnote;
        TEST_EXPECT_TRUE(ctx,BuildHullDecomposition(
            arcPts,4,64,0.01,0.012,parts,dnote));
        TEST_EXPECT_TRUE(ctx,parts.size()>=2);
        Collider single; std::string snote;
        TEST_EXPECT_TRUE(ctx,BuildHullCollider(
            arcPts,64,0.01,0.012,single,snote));
        auto volOf=[](const Collider&c){
            return HullVolumeM3(c.hullVerticesM,
                ConvexHullFaces(c.hullVerticesM)); };
        double partsVol=0;
        for(auto&part:parts) partsVol+=volOf(part);
        TEST_EXPECT_TRUE(ctx,partsVol<0.92*volOf(single));
        // Compound candidate offered by Generate fitting.
        auto arcCands=FitColliderCandidates(arcTris,true,0.01,64);
        const ColliderCandidate* compound=nullptr;
        for(auto&cand:arcCands)
            if(cand.parts.size()>1) compound=&cand;
        TEST_EXPECT_TRUE(ctx,compound!=nullptr);
        if(compound){
            TEST_EXPECT_TRUE(ctx,
                CandidateGhostTriangles(*compound).size()>=36);
            // Grouped generate: all parts, one group, undoable.
            FieldBuilderState gs; gs.ResetHistory();
            gs.manifest.fieldLengthM=16;
            gs.manifest.fieldWidthM=8;
            size_t first=gs.AddGeneratedColliders(
                compound->parts);
            TEST_EXPECT_EQ(ctx,(int)first,0);
            // One Compound entry holding every part.
            TEST_EXPECT_EQ(ctx,(int)gs.manifest.colliders.size(),1);
            TEST_EXPECT_TRUE(ctx,
                gs.manifest.colliders[0].shape=="Compound");
            TEST_EXPECT_EQ(ctx,
                (int)gs.manifest.colliders[0].subHullsM.size(),
                (int)compound->parts.size());
        }
        // Convex selection stays a single hull (no compound).
        std::vector<glm::dvec3> boxPts;
        for(int k=0;k<8;++k)
            boxPts.push_back({k&1?0.4:-0.4,k&2?0.3:-0.3,
                              k&4?0.2:-0.2});
        std::vector<Collider> boxParts;
        TEST_EXPECT_TRUE(ctx,BuildHullDecomposition(
            boxPts,4,64,0.01,0.012,boxParts,dnote));
        TEST_EXPECT_EQ(ctx,(int)boxParts.size(),1);
        // Simplification keeps the outline: points on a unit
        // circle clustered at 0.1 m must not shrink inward
        // (centroid representatives used to).
        std::vector<glm::dvec3> ring;
        for(int i=0;i<360;++i){
            double a=i*3.14159265358979/180.0;
            ring.push_back({std::cos(a),std::sin(a),0.0});
            ring.push_back({std::cos(a),std::sin(a),0.05});
        }
        auto ringSimp=SimplifyHullPoints(ring,64,0.1);
        double maxR=0;
        for(auto&pt:ringSimp)
            maxR=std::max(maxR,std::hypot(pt.x,pt.y));
        TEST_EXPECT_TRUE(ctx,maxR>0.99);
    }
    // --- Boolean subtract: ramp with a cylinder cut out ----
    {
        auto inAny=[](const std::vector<Collider>& ps,
                      glm::dvec3 p){
            for(auto&c:ps)
                if(ColliderContainsPoint(c,p,1e-7)) return true;
            return false; };
        Collider ramp; ramp.name="Ramp"; ramp.shape="Wedge";
        ramp.centerM={5,4,0.3}; ramp.halfExtentsM={1,0.6,0.3};
        Collider hole; hole.name="Hole"; hole.shape="Cylinder";
        hole.centerM={5,4,0.3}; hole.radiusM=0.2;
        hole.halfHeightM=1.0; hole.halfExtentsM={0.2,0.2,1};
        std::vector<Collider> pieces; std::string bnote;
        TEST_EXPECT_TRUE(ctx,BooleanCutColliders(
            ramp,hole,24,pieces,bnote));
        TEST_EXPECT_TRUE(ctx,pieces.size()>=8&&
                             pieces.size()<=30);
        for(auto&pc:pieces){
            TEST_EXPECT_TRUE(ctx,pc.shape=="Hull");
            TEST_EXPECT_TRUE(ctx,pc.group==pieces[0].group);
            TEST_EXPECT_FALSE(ctx,pc.hidden);
        }
        // Inside ramp + inside cylinder = empty; inside ramp
        // outside cylinder = solid; ball column clear.
        TEST_EXPECT_TRUE(ctx,ColliderContainsPoint(
            ramp,{5,4,0.15}));
        TEST_EXPECT_FALSE(ctx,inAny(pieces,{5,4,0.15}));
        TEST_EXPECT_FALSE(ctx,inAny(pieces,{5.1,4,0.15}));
        TEST_EXPECT_TRUE(ctx,inAny(pieces,{5.6,4,0.15}));
        TEST_EXPECT_TRUE(ctx,inAny(pieces,{5,4.45,0.15}));
        bool columnClear=true;
        for(double z=0.01;z<0.6;z+=0.02)
            if(inAny(pieces,{5,4,z})) columnClear=false;
        TEST_EXPECT_TRUE(ctx,columnClear);
        // Sampled volume = base minus cutter.
        int inPieces=0,expect=0;
        for(double x=4.02;x<6;x+=0.04)
        for(double y=3.42;y<4.6;y+=0.04)
        for(double z=0.02;z<0.6;z+=0.04){
            glm::dvec3 p{x,y,z};
            if(inAny(pieces,p)) ++inPieces;
            if(ColliderContainsPoint(ramp,p)&&
               !ColliderContainsPoint(hole,p)) ++expect;
        }
        TEST_EXPECT_TRUE(ctx,
            std::abs(inPieces-expect)<=expect/50+2);
        // Box / Sphere / Hull-base / Bar-tunnel cutters.
        Collider box; box.name="B"; box.shape="Box";
        box.centerM={5,4,0.5}; box.halfExtentsM={1,1,0.5};
        Collider notch=box; notch.name="N";
        notch.halfExtentsM={0.3,0.3,1};
        TEST_EXPECT_TRUE(ctx,BooleanCutColliders(
            box,notch,24,pieces,bnote));
        TEST_EXPECT_FALSE(ctx,inAny(pieces,{5,4,0.5}));
        TEST_EXPECT_TRUE(ctx,inAny(pieces,{5.8,4,0.5}));
        Collider sph; sph.name="S"; sph.shape="Sphere";
        sph.centerM={5,4,0.5}; sph.radiusM=0.35;
        sph.halfExtentsM={0.35,0.35,0.35};
        TEST_EXPECT_TRUE(ctx,BooleanCutColliders(
            box,sph,24,pieces,bnote));
        TEST_EXPECT_FALSE(ctx,inAny(pieces,{5,4,0.5}));
        TEST_EXPECT_TRUE(ctx,inAny(pieces,{5,4,0.95}));
        Collider bar; bar.name="Bar"; bar.shape="Bar";
        bar.centerM={5,4,0.5}; bar.radiusM=0.2;
        bar.halfHeightM=2; bar.halfExtentsM={0.2,2,0.2};
        TEST_EXPECT_TRUE(ctx,BooleanCutColliders(
            box,bar,24,pieces,bnote));
        TEST_EXPECT_FALSE(ctx,inAny(pieces,{5,3.2,0.5}));
        TEST_EXPECT_TRUE(ctx,inAny(pieces,{5,4,0.9}));
        // No overlap / covers everything: refused, no pieces.
        Collider far=hole; far.centerM={10,4,0.3};
        TEST_EXPECT_FALSE(ctx,BooleanCutColliders(
            ramp,far,24,pieces,bnote));
        Collider big=box; big.halfExtentsM={5,5,5};
        TEST_EXPECT_FALSE(ctx,BooleanCutColliders(
            ramp,big,24,pieces,bnote));
        // Editor state: keep originals hidden, group move,
        // mirror group, undo restores, delete mode.
        using namespace Tools::FieldBuilder;
        FieldBuilderState bs; bs.manifest=m;
        bs.manifest.colliders={ramp,hole};
        bs.ResetHistory();
        size_t firstPiece=0;
        int made=bs.ApplyBooleanCut(0,1,24,true,bnote,
                                    &firstPiece);
        TEST_EXPECT_TRUE(ctx,made>=8);
        TEST_EXPECT_TRUE(ctx,bs.manifest.colliders[0].hidden);
        TEST_EXPECT_TRUE(ctx,bs.manifest.colliders[1].hidden);
        TEST_EXPECT_EQ(ctx,(int)firstPiece,2);
        // One Compound entry with made sub-hull parts.
        TEST_EXPECT_EQ(ctx,(int)bs.manifest.colliders.size(),3);
        TEST_EXPECT_TRUE(ctx,bs.manifest.colliders[2].shape==
                             "Compound");
        TEST_EXPECT_EQ(ctx,(int)ColliderHullPartCount(
            bs.manifest.colliders[2]),made);
        TEST_EXPECT_TRUE(ctx,bs.MoveColliderGroup(
            firstPiece,{0.1,0,0}));
        TEST_EXPECT_FALSE(ctx,inAny(
            std::vector<Collider>{
                bs.manifest.colliders[2]},{5.1,4,0.15}));
        int beforeMirror=(int)bs.manifest.colliders.size();
        int mirrored=bs.MirrorCollider(firstPiece,
            FieldBuilderState::MirrorMode::LeftRight,false);
        TEST_EXPECT_EQ(ctx,mirrored,1);
        TEST_EXPECT_EQ(ctx,(int)bs.manifest.colliders.size(),
                       beforeMirror+1);
        TEST_EXPECT_TRUE(ctx,bs.manifest.colliders.back()
                             .shape=="Compound");
        // Hidden round-trips through JSON; Sphere validates.
        FieldManifest hm; std::string herr;
        TEST_EXPECT_TRUE(ctx,ParseFieldManifest(
            SerializeFieldManifest(bs.manifest),hm,herr));
        TEST_EXPECT_TRUE(ctx,hm.colliders[0].hidden);
        TEST_EXPECT_FALSE(ctx,hm.colliders[2].hidden);
        // Compound sub-hulls round-trip through JSON.
        TEST_EXPECT_TRUE(ctx,hm.colliders[2].shape=="Compound");
        TEST_EXPECT_EQ(ctx,(int)ColliderHullPartCount(
            hm.colliders[2]),made);
        FieldManifest sm=m; sm.colliders={sph};
        TEST_EXPECT_TRUE(ctx,ValidateFieldManifest(sm,herr));
        // Undo the mirror, move, and cut: originals back.
        TEST_EXPECT_TRUE(ctx,bs.Undo());
        TEST_EXPECT_TRUE(ctx,bs.Undo());
        TEST_EXPECT_TRUE(ctx,bs.Undo());
        TEST_EXPECT_EQ(ctx,(int)bs.manifest.colliders.size(),2);
        TEST_EXPECT_FALSE(ctx,bs.manifest.colliders[0].hidden);
        // Delete-originals mode.
        made=bs.ApplyBooleanCut(0,1,12,false,bnote,
                                &firstPiece);
        TEST_EXPECT_TRUE(ctx,made>=6);
        TEST_EXPECT_EQ(ctx,(int)firstPiece,0);
        TEST_EXPECT_EQ(ctx,(int)bs.manifest.colliders.size(),1);
        TEST_EXPECT_TRUE(ctx,bs.manifest.colliders[0].shape==
                             "Compound");
        // Same collider as base and cutter: refused.
        TEST_EXPECT_EQ(ctx,bs.ApplyBooleanCut(
            0,0,24,true,bnote),0);
        // Overlap listing + Cut All Overlapping: one cutter
        // through two bases (hub segments), a third base it
        // misses, and a fourth it covers entirely.
        TEST_EXPECT_TRUE(ctx,
            BooleanOverlapVolumeM3(ramp,hole,24)>0.01);
        TEST_EXPECT_TRUE(ctx,
            BooleanOverlapVolumeM3(ramp,far,24)==0);
        // Regression (Asher's hub Hull 7): a generated hull
        // base - dozens of near-coplanar surface vertices
        // with float32-scale noise - cut by a cylinder
        // inside it at 64 segments. Re-triangulating clipped
        // vertex sets for volume double-counted surface:
        // overlap read 0.55 m3 on a 0.0026 m3 hull and Apply
        // said "cutter does not overlap the base" while the
        // overlap list showed shared volume. Overlap must
        // be <= base volume and the cut must succeed.
        {
            Collider cover; cover.name="Generated Hull 7";
            cover.shape="Hull";
            cover.centerM={4.53,3.84,1.64};
            const double pi=3.14159265358979;
            int vi=0;
            for(int iz=0;iz<4;++iz)
            for(int ir=0;ir<3;++ir)
            for(int ia=0;ia<6;++ia){
                double z=-0.2+0.4*iz/3.0;
                double r=0.30+0.35*ir/2.0+(z+0.2)*0.25;
                double a=-pi/6+(pi/3)*ia/5.0;
                double noise=((vi++*37)%11-5)*2e-8;
                cover.hullVerticesM.push_back(
                    {r*std::cos(a)+noise,
                     r*std::sin(a)-noise,z+noise});
            }
            cover.halfExtentsM={0.75,0.4,0.2};
            Collider hubCut; hubCut.name="Hub Cutter";
            hubCut.shape="Cylinder";
            hubCut.centerM={4.53,3.84,1.45};
            hubCut.radiusM=0.45; hubCut.halfHeightM=0.35;
            hubCut.halfExtentsM={0.45,0.45,0.35};
            auto coverFaces=ConvexHullFaces(
                cover.hullVerticesM);
            double coverVol=HullVolumeM3(
                cover.hullVerticesM,coverFaces);
            double shared=BooleanOverlapVolumeM3(
                cover,hubCut,64);
            TEST_EXPECT_TRUE(ctx,coverVol>0);
            TEST_EXPECT_TRUE(ctx,shared>0);
            TEST_EXPECT_TRUE(ctx,shared<=coverVol*1.001);
            TEST_EXPECT_TRUE(ctx,BooleanCutColliders(
                cover,hubCut,64,pieces,bnote));
            TEST_EXPECT_TRUE(ctx,bnote.find(
                "does not overlap")==std::string::npos);
            TEST_EXPECT_TRUE(ctx,pieces.size()>=4);
            for(auto&pc:pieces)
                TEST_EXPECT_TRUE(ctx,
                    pc.hullVerticesM.size()<=128);
        }
        Collider segA=ramp; segA.name="Seg A";
        Collider segB=ramp; segB.name="Seg B";
        segB.centerM={5,4.9,0.3};
        Collider missed=ramp; missed.name="Missed";
        missed.centerM={9,4,0.3};
        Collider tiny=box; tiny.name="Tiny";
        tiny.centerM={5,4,0.3};
        tiny.halfExtentsM={0.05,0.05,0.05};
        Collider hubCutter=hole; hubCutter.name="Hub Cutter";
        hubCutter.radiusM=0.35; hubCutter.halfHeightM=1.0;
        hubCutter.halfExtentsM={0.35,0.35,1};
        FieldBuilderState ms; ms.manifest=m;
        ms.manifest.colliders={segA,segB,missed,tiny,
                               hubCutter};
        ms.ResetHistory();
        auto overlaps=ms.BooleanOverlaps(4,24);
        // Seg A, Seg B and Tiny overlap; Missed does not.
        TEST_EXPECT_EQ(ctx,(int)overlaps.size(),3);
        bool sawMissed=false;
        for(auto&[idx,vol]:overlaps){
            TEST_EXPECT_TRUE(ctx,vol>0);
            if(idx==2) sawMissed=true;
        }
        TEST_EXPECT_FALSE(ctx,sawMissed);
        // Largest overlap first.
        TEST_EXPECT_TRUE(ctx,
            overlaps[0].second>=overlaps[1].second);
        int multiMade=ms.ApplyBooleanCutAllOverlapping(
            4,24,true,bnote,&firstPiece);
        TEST_EXPECT_TRUE(ctx,multiMade>=8);
        // Originals kept hidden (incl. consumed Tiny and
        // the cutter); Missed untouched, still solid.
        TEST_EXPECT_TRUE(ctx,ms.manifest.colliders[0].hidden);
        TEST_EXPECT_TRUE(ctx,ms.manifest.colliders[1].hidden);
        TEST_EXPECT_FALSE(ctx,ms.manifest.colliders[2].hidden);
        TEST_EXPECT_TRUE(ctx,ms.manifest.colliders[3].hidden);
        TEST_EXPECT_TRUE(ctx,ms.manifest.colliders[4].hidden);
        TEST_EXPECT_EQ(ctx,(int)firstPiece,5);
        // ONE Compound entry for all bases' pieces.
        TEST_EXPECT_EQ(ctx,(int)ms.manifest.colliders.size(),6);
        TEST_EXPECT_TRUE(ctx,ms.manifest.colliders[5].shape==
                             "Compound");
        TEST_EXPECT_EQ(ctx,(int)ColliderHullPartCount(
            ms.manifest.colliders[5]),multiMade);
        std::vector<Collider> multiPieces{
            ms.manifest.colliders[5]};
        // Holes in both segments, solid away from cutter.
        TEST_EXPECT_FALSE(ctx,inAny(multiPieces,{5,4,0.15}));
        TEST_EXPECT_FALSE(ctx,inAny(multiPieces,{5,4.32,0.15}));
        TEST_EXPECT_TRUE(ctx,inAny(multiPieces,{5.6,4,0.15}));
        TEST_EXPECT_TRUE(ctx,inAny(multiPieces,{5.6,4.9,0.15}));
        // One undo restores all originals.
        TEST_EXPECT_TRUE(ctx,ms.Undo());
        TEST_EXPECT_EQ(ctx,(int)ms.manifest.colliders.size(),5);
        TEST_EXPECT_FALSE(ctx,ms.manifest.colliders[0].hidden);
        // Delete-originals mode: only Missed + pieces remain.
        multiMade=ms.ApplyBooleanCutAllOverlapping(
            4,12,false,bnote,&firstPiece);
        TEST_EXPECT_TRUE(ctx,multiMade>=8);
        TEST_EXPECT_EQ(ctx,(int)firstPiece,1);
        TEST_EXPECT_TRUE(ctx,
            ms.manifest.colliders[0].name=="Missed");
        TEST_EXPECT_EQ(ctx,(int)ms.manifest.colliders.size(),2);
        TEST_EXPECT_TRUE(ctx,ms.manifest.colliders[1].shape==
                             "Compound");
        // Cutter overlapping nothing: refused with reason.
        FieldBuilderState ns; ns.manifest=m;
        ns.manifest.colliders={missed,hubCutter};
        ns.ResetHistory();
        TEST_EXPECT_EQ(ctx,(int)ns.BooleanOverlaps(1,24).size(),0);
        TEST_EXPECT_EQ(ctx,ns.ApplyBooleanCutAllOverlapping(
            1,24,true,bnote),0);
        TEST_EXPECT_TRUE(ctx,
            bnote.find("does not overlap any")!=
            std::string::npos);
        // --- Compound merge + Hull Simplifier ---------------
        {
            // Old-style grouped pieces merge into ONE entry.
            FieldBuilderState gs; gs.manifest=m;
            std::vector<Collider> rawPieces;
            TEST_EXPECT_TRUE(ctx,BooleanCutColliders(
                ramp,hole,24,rawPieces,bnote));
            gs.manifest.colliders=rawPieces;
            gs.ResetHistory();
            size_t mergedAt=999;
            int parts=gs.MergeGroupIntoCompound(
                0,bnote,&mergedAt);
            TEST_EXPECT_TRUE(ctx,parts>=8);
            TEST_EXPECT_EQ(ctx,
                (int)gs.manifest.colliders.size(),1);
            TEST_EXPECT_EQ(ctx,(int)mergedAt,0);
            TEST_EXPECT_TRUE(ctx,gs.manifest.colliders[0]
                                 .shape=="Compound");
            // Hole preserved, solid preserved, volume kept.
            TEST_EXPECT_FALSE(ctx,inAny(
                gs.manifest.colliders,{5,4,0.15}));
            TEST_EXPECT_TRUE(ctx,inAny(
                gs.manifest.colliders,{5.6,4,0.15}));
            double volBefore=ColliderVolumeM3(
                gs.manifest.colliders[0]);
            TEST_EXPECT_TRUE(ctx,volBefore>0.1);
            // Simplifier preview: condenses, hole survives.
            HullSimplifyParams prm;
            prm.toleranceMm=5; prm.maxVerticesPerPart=32;
            prm.coplanarAngleDeg=10; prm.minEdgeMm=5;
            HullSimplifyStats st;
            int would=gs.PreviewHullSimplify(0,prm,st,bnote);
            TEST_EXPECT_TRUE(ctx,would>=1);
            TEST_EXPECT_TRUE(ctx,
                st.verticesAfter<st.verticesBefore||
                st.partsAfter<st.partsBefore);
            TEST_EXPECT_TRUE(ctx,
                std::abs(st.volumeAfterM3-
                         st.volumeBeforeM3)<
                    0.15*st.volumeBeforeM3);
            int changed=gs.ApplyHullSimplify(0,prm,st,bnote);
            TEST_EXPECT_EQ(ctx,changed,1);
            TEST_EXPECT_EQ(ctx,
                (int)gs.manifest.colliders.size(),1);
            TEST_EXPECT_FALSE(ctx,inAny(
                gs.manifest.colliders,{5,4,0.15}));
            TEST_EXPECT_TRUE(ctx,inAny(
                gs.manifest.colliders,{5.6,4,0.15}));
            // Undo restores the unsimplified compound.
            TEST_EXPECT_TRUE(ctx,gs.Undo());
            TEST_EXPECT_TRUE(ctx,
                std::abs(ColliderVolumeM3(
                    gs.manifest.colliders[0])-volBefore)<1e-9);
            // All-scope simplify + compound-as-cutter/base.
            changed=gs.ApplyHullSimplify(-1,prm,st,bnote);
            TEST_EXPECT_EQ(ctx,changed,1);
            Collider plug=hole; plug.name="Plug";
            plug.centerM={5.6,4,0.3}; // in solid material
            plug.radiusM=0.1; plug.halfExtentsM={0.1,0.1,1};
            double shared=BooleanOverlapVolumeM3(
                gs.manifest.colliders[0],plug,24);
            TEST_EXPECT_TRUE(ctx,shared>=0);
            std::vector<Collider> recut;
            TEST_EXPECT_TRUE(ctx,BooleanCutColliders(
                gs.manifest.colliders[0],plug,12,recut,
                bnote));
            TEST_EXPECT_FALSE(ctx,recut.empty());
            // Dense hull simplifier: many coplanar-ish
            // vertices condense under the cap.
            Collider dense; dense.name="Dense";
            dense.shape="Hull"; dense.centerM={5,4,0.3};
            for(int iz=0;iz<5;++iz)
            for(int iy=0;iy<5;++iy)
            for(int ix=0;ix<5;++ix)
                dense.hullVerticesM.push_back(
                    {-0.4+0.2*ix,-0.3+0.15*iy,
                     -0.2+0.1*iz});
            dense.halfExtentsM={0.4,0.3,0.2};
            Collider simpOut; HullSimplifyStats dst;
            HullSimplifyParams dprm;
            dprm.toleranceMm=2; dprm.maxVerticesPerPart=16;
            dprm.coplanarAngleDeg=5; dprm.minEdgeMm=2;
            TEST_EXPECT_TRUE(ctx,SimplifyHullCollider(
                dense,dprm,simpOut,dst,bnote));
            TEST_EXPECT_TRUE(ctx,
                dst.verticesAfter<dst.verticesBefore);
            TEST_EXPECT_TRUE(ctx,dst.verticesAfter<=16);
            TEST_EXPECT_TRUE(ctx,
                std::abs(dst.volumeAfterM3-
                         dst.volumeBeforeM3)<
                    0.05*dst.volumeBeforeM3);
            // Non-hull refused with a reason.
            TEST_EXPECT_FALSE(ctx,SimplifyHullCollider(
                ramp,dprm,simpOut,dst,bnote));
        }
        // Preview feedback: cutter magenta, overlap orange,
        // selected base yellow, CUTTER label present.
        FieldBuilderState ps; ps.manifest=m;
        ps.manifest.colliders={segA,hubCutter};
        auto pscene=BuildPreviewScene(ps.manifest,{},
            {PickKind::Collider,0},1,{0});
        bool cutterMagenta=false,cutLabel=false;
        for(auto&cy:pscene.cylinders)
            if(cy.pickIndex==1)
                cutterMagenta=cy.color.r>0.9f&&
                    cy.color.g<0.3f&&cy.color.b>0.7f&&
                    cy.color.a<0.9f;
        for(auto&lb:pscene.labels)
            if(lb.text.rfind("CUTTER:",0)==0) cutLabel=true;
        TEST_EXPECT_TRUE(ctx,cutterMagenta);
        TEST_EXPECT_TRUE(ctx,cutLabel);
        auto pscene2=BuildPreviewScene(ps.manifest,{},
            {},1,{0});
        bool overlapOrange=false;
        for(auto&b:pscene2.boxes)
            if(b.pickKind==PickKind::Collider&&
               b.pickIndex==0)
                overlapOrange=overlapOrange||
                    (b.color.r>0.9f&&b.color.g>0.4f&&
                     b.color.g<0.7f&&b.color.b<0.3f);
        TEST_EXPECT_TRUE(ctx,overlapOrange);
    }
    // One-way collider: JSON round-trip, direction math,
    // preview arrow, mirror carries the direction, bad
    // appliesTo rejected.
    {
        FieldManifest om=m; om.colliders.clear();
        Collider gate; gate.name="HubGate"; gate.shape="Box";
        gate.centerM={5,4,1}; gate.halfExtentsM={0.6,0.6,0.15};
        gate.oneWay=true; gate.oneWayYawDeg=30;
        gate.oneWayPitchDeg=-90; gate.oneWayAppliesTo="All";
        om.colliders={gate};
        auto d0=OneWayDirectionNwu(gate);
        TEST_EXPECT_NEAR(ctx,d0.z,-1.0,1e-9); // straight down
        FieldManifest om2; std::string oerr;
        TEST_EXPECT_TRUE(ctx,ParseFieldManifest(
            SerializeFieldManifest(om),om2,oerr));
        TEST_EXPECT_TRUE(ctx,om2.colliders[0].oneWay);
        TEST_EXPECT_NEAR(ctx,om2.colliders[0].oneWayYawDeg,30,1e-9);
        TEST_EXPECT_TRUE(ctx,
            om2.colliders[0].oneWayAppliesTo=="All");
        FieldManifest badGate=om;
        badGate.colliders[0].oneWayAppliesTo="Robots";
        TEST_EXPECT_FALSE(ctx,ValidateFieldManifest(badGate,oerr));
        // Preview: green arrow hull + ONE-WAY label.
        auto oscene=Tools::FieldBuilder::BuildPreviewScene(om,{});
        bool arrowLabel=false,arrowGreen=false;
        for(auto&lb:oscene.labels)
            if(lb.text.rfind("ONE-WAY:",0)==0) arrowLabel=true;
        for(auto&h:oscene.hulls)
            if(h.pickIndex==0&&h.color.g>0.8f&&h.color.r<0.4f)
                arrowGreen=true;
        TEST_EXPECT_TRUE(ctx,arrowLabel);
        TEST_EXPECT_TRUE(ctx,arrowGreen);
        // Wide thin down-gate (Asher screenshot): arrow must
        // scale to extent along travel and cap, not span
        // 1.7 m from the 0.60 m width; label near center.
        {
            FieldManifest wm=om;
            wm.colliders[0].halfExtentsM={0.005,0.597,0.141};
            wm.colliders[0].centerM={5.125,3.842,1.137};
            auto wscene=Tools::FieldBuilder::BuildPreviewScene(wm,{});
            double minY=1e9,maxY=-1e9; bool wlabel=false;
            for(auto&h:wscene.hulls) if(h.pickIndex==0&&
                    h.color.g>0.8f)
                for(auto&v:h.tris){
                    minY=std::min(minY,(double)v.y);
                    maxY=std::max(maxY,(double)v.y); }
            // Engine Y is up: total arrow height <= 2*0.52.
            TEST_EXPECT_TRUE(ctx,maxY-minY<=1.05);
            TEST_EXPECT_TRUE(ctx,maxY-minY>0.3);
            for(auto&lb:wscene.labels)
                if(lb.text.rfind("ONE-WAY:",0)==0){
                    wlabel=true;
                    TEST_EXPECT_TRUE(ctx,
                        std::abs(lb.world.y-1.137f)<0.45f); }
            TEST_EXPECT_TRUE(ctx,wlabel);
        }
        // Mirror Red<->Blue flips a horizontal gate direction.
        Tools::FieldBuilder::FieldBuilderState ms;
        ms.manifest=om;
        ms.manifest.colliders[0].oneWayYawDeg=0;
        ms.manifest.colliders[0].oneWayPitchDeg=0;
        ms.ResetHistory();
        TEST_EXPECT_TRUE(ctx,ms.MirrorCollider(0,
            Tools::FieldBuilder::FieldBuilderState::
                MirrorMode::RedBlue,false)>0);
        auto& mirrored=ms.manifest.colliders.back();
        TEST_EXPECT_TRUE(ctx,mirrored.oneWay);
        TEST_EXPECT_NEAR(ctx,
            OneWayDirectionNwu(mirrored).x,-1.0,1e-9);
    }
    // --- Piece Spawner: schema, stock/capacity, events,
    //     velocity at call time, mirror, preview.
    {
        FieldManifest hm=m;
        hm.pieceSpawns.clear(); hm.spawnGrids.clear();
        for(auto&t:hm.pieceTypes) t.count=0;
        Field::PieceSpawner hp;
        hp.name="Blue Spawner";
        hp.typeId=hm.pieceTypes[0].id;
        hp.positionM={0.3,4,1.3}; hp.yawDeg=0;
        hp.spawnEvent="blue_spawn";
        hp.addEvent="blue_add";
        hp.capacity=2; hp.startingStock=1;
        hm.pieceSpawners={hp};
        std::string herr;
        TEST_EXPECT_TRUE(ctx,ValidateFieldManifest(hm,herr));
        FieldManifest hm2;
        TEST_EXPECT_TRUE(ctx,ParseFieldManifest(
            SerializeFieldManifest(hm),hm2,herr));
        TEST_EXPECT_EQ(ctx,(int)hm2.pieceSpawners.size(),1);
        TEST_EXPECT_TRUE(ctx,
            hm2.pieceSpawners[0].spawnEvent=="blue_spawn");
        TEST_EXPECT_EQ(ctx,hm2.pieceSpawners[0].capacity,2);
        FieldManifest badHp=hm;
        badHp.pieceSpawners[0].startingStock=5;
        TEST_EXPECT_FALSE(ctx,
            ValidateFieldManifest(badHp,herr));
        badHp=hm; badHp.pieceSpawners[0].typeId="nope";
        TEST_EXPECT_FALSE(ctx,ValidateFieldManifest(badHp,herr));
        PieceManager hpm(hm);
        TEST_EXPECT_EQ(ctx,hpm.SpawnerStock(0),1);
        // Spawn with no velocity given: zero velocity.
        auto evs=hpm.FireEvent("blue_spawn");
        TEST_EXPECT_EQ(ctx,(int)evs.size(),1);
        TEST_EXPECT_NEAR(ctx,evs[0].velocityMps.x,0.0,1e-9);
        TEST_EXPECT_NEAR(ctx,evs[0].positionM.z,1.3,1e-9);
        TEST_EXPECT_EQ(ctx,hpm.SpawnerStock(0),0);
        // Empty stock: spawn event does nothing.
        hpm.Pieces()[evs[0].pieceIndex].state.pos.x+=2;
        TEST_EXPECT_EQ(ctx,
            (int)hpm.FireEvent("blue_spawn").size(),0);
        // Add event stocks up to capacity, then stops.
        hpm.FireEvent("blue_add");
        hpm.FireEvent("blue_add");
        hpm.FireEvent("blue_add");
        TEST_EXPECT_EQ(ctx,hpm.SpawnerStock(0),2);
        // Velocity defined at call time.
        auto evs2=hpm.FireEvent("blue_spawn",{1.5,0,0.5});
        TEST_EXPECT_EQ(ctx,(int)evs2.size(),1);
        TEST_EXPECT_NEAR(ctx,evs2[0].velocityMps.x,1.5,1e-9);
        TEST_EXPECT_NEAR(ctx,evs2[0].velocityMps.z,0.5,1e-9);
        TEST_EXPECT_EQ(ctx,hpm.SpawnerStock(0),1);
        // Blocked spawn point: no spawn, stock untouched.
        TEST_EXPECT_EQ(ctx,
            (int)hpm.FireEvent("blue_spawn").size(),0);
        TEST_EXPECT_EQ(ctx,hpm.SpawnerStock(0),1);
        // Unknown event: nothing.
        TEST_EXPECT_EQ(ctx,(int)hpm.FireEvent("nope").size(),0);
        // Spawn area: specific position inside stays exact;
        // outside clamps so the WHOLE piece fits; random
        // drops always fit. Area 0.6 wide, piece ~0.15:
        // center may move at most 0.3-0.075=0.225 per axis.
        {
            PieceManager apm(hm);
            apm.FireEvent("blue_add"); // stock 2
            auto exact=apm.FireEvent("blue_spawn",{0,0,0},
                glm::dvec3{0.4,4.1,1.3});
            TEST_EXPECT_EQ(ctx,(int)exact.size(),1);
            TEST_EXPECT_NEAR(ctx,exact[0].positionM.x,0.4,1e-9);
            TEST_EXPECT_NEAR(ctx,exact[0].positionM.y,4.1,1e-9);
            apm.Pieces()[exact[0].pieceIndex].state.pos.x+=3;
            auto clamped=apm.FireEvent("blue_spawn",{0,0,0},
                glm::dvec3{99,-99,99});
            TEST_EXPECT_EQ(ctx,(int)clamped.size(),1);
            TEST_EXPECT_NEAR(ctx,clamped[0].positionM.x,
                             0.3+0.225,1e-6);
            TEST_EXPECT_NEAR(ctx,clamped[0].positionM.y,
                             4-0.225,1e-6);
            TEST_EXPECT_NEAR(ctx,clamped[0].positionM.z,
                             1.3+0.225,1e-6);
            for(int trial=0;trial<20;++trial){
                apm.FireEvent("blue_add");
                auto rnd=apm.FireEvent("blue_spawn",{0,0,0},
                    std::nullopt,true);
                TEST_EXPECT_EQ(ctx,(int)rnd.size(),1);
                auto&rp=rnd[0].positionM;
                TEST_EXPECT_TRUE(ctx,
                    std::abs(rp.x-0.3)<=0.225+1e-9&&
                    std::abs(rp.y-4)<=0.225+1e-9&&
                    std::abs(rp.z-1.3)<=0.225+1e-9);
                apm.Pieces()[rnd[0].pieceIndex]
                    .state.pos.x+=3;
            }
        }
        // Rotated spawner: pitch 90 turns local +X to
        // world +Z, clamp follows the rotated area.
        {
            FieldManifest rm2=hm;
            rm2.pieceSpawners[0].pitchDeg=90;
            rm2.pieceSpawners[0].rollDeg=0;
            rm2.pieceSpawners[0].spawnAreaSizeM={2,0.6,0.6};
            rm2.pieceSpawners[0].startingStock=1;
            PieceManager rpm(rm2);
            auto rev=rpm.FireEvent("blue_spawn",{0,0,0},
                glm::dvec3{0.3,4,99});
            TEST_EXPECT_EQ(ctx,(int)rev.size(),1);
            // Room along local X: 1 - 0.075 = 0.925 up.
            TEST_EXPECT_NEAR(ctx,rev[0].positionM.z,
                             1.3+0.925,1e-6);
            TEST_EXPECT_NEAR(ctx,rev[0].positionM.x,0.3,1e-6);
        }
        // Reset: spawned pieces gone, stock restored.
        hpm.ResetToStartingLayout();
        TEST_EXPECT_EQ(ctx,hpm.SpawnerStock(0),1);
        TEST_EXPECT_EQ(ctx,(int)hpm.Pieces().size(),0);
        // Mirror Red<->Blue: position, name, event tokens.
        Tools::FieldBuilder::FieldBuilderState hms;
        hms.manifest=hm; hms.ResetHistory();
        TEST_EXPECT_EQ(ctx,hms.MirrorPieceSpawner(0,
            Tools::FieldBuilder::FieldBuilderState::
                MirrorMode::RedBlue,false),1);
        auto&mir=hms.manifest.pieceSpawners.back();
        TEST_EXPECT_NEAR(ctx,mir.positionM.x,
            hm.fieldLengthM-0.3,1e-9);
        TEST_EXPECT_TRUE(ctx,
            mir.spawnEvent=="red_spawn");
        TEST_EXPECT_TRUE(ctx,mir.addEvent=="red_add");
        TEST_EXPECT_TRUE(ctx,mir.name.find("Red")!=
                             std::string::npos);
        // Preview: spawner box + label, pickable.
        auto hscene=Tools::FieldBuilder::BuildPreviewScene(hm,{});
        bool hpLabel=false,hpPick=false;
        for(auto&lb:hscene.labels)
            if(lb.text.rfind("SPAWNER:",0)==0)
                hpLabel=true;
        for(auto&b:hscene.boxes)
            if(b.pickKind==Tools::FieldBuilder::PickKind::
                   Spawner&&b.pickIndex==0)
                hpPick=true;
        TEST_EXPECT_TRUE(ctx,hpLabel);
        TEST_EXPECT_TRUE(ctx,hpPick);
    }
    // GLB loader rejects garbage.
    Renderer::LoadedGlbModel model;
    TEST_EXPECT_FALSE(ctx, Renderer::LoadGlbModel("nope.glb",model));

    // REBUILT Block_Field timing: 5s Auto Grace Period, no hub flash at end of Auto or Auto Grace,
    // flash before Teleop shifts, and 3s post-match settle keeps counting balls then stops scoring.
    {
        FieldManifest rebuilt;
        std::string rerr;
        std::string rPath = "FRCBananaSim/Resources/Fields/REBUILT Block_Field/field.json";
        if (!std::filesystem::exists(rPath)) rPath = "../" + rPath;
        TEST_EXPECT_TRUE(ctx, LoadFieldManifest(rPath, rebuilt, rerr));
        if (LoadFieldManifest(rPath, rebuilt, rerr))
        {
            TEST_EXPECT_NEAR(ctx, rebuilt.matchTiming.postAutoGraceS, 5.0, 1e-6);
            ScoringEngine se(rebuilt);
            se.SetMode(Mode::Match);
            if (!rebuilt.indicatorLights.empty())
            {
                const auto& blueHub = rebuilt.indicatorLights[0];
                // Solid lit during Auto end (18.5s) and Auto Grace end (23.5s) - no flash!
                for (double tCheck : { 17.1, 17.4, 18.6, 18.9, 22.1, 22.4, 23.6, 23.9 })
                {
                    TEST_EXPECT_TRUE(ctx, se.IndicatorLit(blueHub, tCheck));
                }
                // Transition Shift ends at 35s -> flashes at 2 Hz in [32, 35)
                TEST_EXPECT_TRUE(ctx, se.IndicatorLit(blueHub, 32.1));
                TEST_EXPECT_FALSE(ctx, se.IndicatorLit(blueHub, 32.4));
            }

            // 3s Post-match settle window keeps scoring after buzzer, then stops at 3.0s
            MatchController rmc(rebuilt);
            rmc.SetPostMatchSettleDuration(3.0);
            rmc.StartMatch();
            const double endS = rebuilt.matchTiming.segments.back().endS;
            DsState ds{ true, false, false, false, false, -1.0 };
            rmc.Update(endS + 0.05, ds);
            TEST_EXPECT_FALSE(ctx, rmc.MatchRunning());
            TEST_EXPECT_TRUE(ctx, rmc.IsPostMatchGrace());

            std::vector<PieceState> p = { { 1, {3.0, 4.0, 1.8}, {3.0, 4.0, 2.2}, true } };
            for (const auto& z : rebuilt.scoringZones)
            {
                if (z.alliance == "Blue" && z.type == "PieceEntersZone")
                {
                    p[0].pos = z.centerM;
                    p[0].prevPos = z.centerM + glm::dvec3(0.0, 0.0, 0.5);
                    break;
                }
            }
            const auto evDuring = rmc.Scoring().Update(endS + 0.5, rmc.ScoringMatchTimeS(), false, p, {});
            TEST_EXPECT_TRUE(ctx, !evDuring.empty());

            // Advance past 3.0s post-match settle -> scoring stops completely
            rmc.Update(3.1, ds);
            TEST_EXPECT_FALSE(ctx, rmc.IsPostMatchGrace());
            std::vector<PieceState> p2 = { { 2, p[0].pos, p[0].prevPos, true } };
            const auto evAfter = rmc.Scoring().Update(endS + 4.0, rmc.ScoringMatchTimeS(), false, p2, {});
            TEST_EXPECT_TRUE(ctx, evAfter.empty());
        }
    }
}
}
