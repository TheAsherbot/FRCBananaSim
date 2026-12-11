
#include "Field/FieldTest.h"
#include "Field/FieldSchema.h"
#include "Field/FieldLoader.h"
#include "Field/WpilibAprilTagImport.h"
#include "Field/ScoringEngine.h"
#include "Field/MatchController.h"
#include "Field/PieceManager.h"
#include "Renderer/GlbMeshLoader.h"
#include "Tools/FieldBuilder/FieldBuilderState.h"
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
    // Pack discovery for the FieldBuilder dropdown: only folders with
    // field.json, sorted by name.
    {
        namespace fs=std::filesystem;
        fs::path root=fs::temp_directory_path()/"banana_fields_fixture";
        fs::remove_all(root);
        fs::create_directories(root/"Zeta_2099");
        fs::create_directories(root/"Alpha_2098");
        fs::create_directories(root/"NotAPack");
        { std::ofstream f(root/"Zeta_2099"/"field.json"); f<<"{}"; }
        { std::ofstream f(root/"Alpha_2098"/"field.json"); f<<"{}"; }
        auto packs=Tools::FieldBuilder::DiscoverFieldPacks(root);
        TEST_EXPECT_EQ(ctx,(int)packs.size(),2);
        if(packs.size()==2){
            TEST_EXPECT_TRUE(ctx,packs[0].name=="Alpha_2098");
            TEST_EXPECT_TRUE(ctx,packs[1].name=="Zeta_2099");
            TEST_EXPECT_TRUE(ctx,packs[0].dir==root/"Alpha_2098");
        }
        TEST_EXPECT_EQ(ctx,(int)Tools::FieldBuilder::DiscoverFieldPacks(root/"missing").size(),0);
        fs::remove_all(root);
    }
    // GLB loader rejects garbage.
    Renderer::LoadedGlbModel model;
    TEST_EXPECT_FALSE(ctx, Renderer::LoadGlbModel("nope.glb",model));
}
}
