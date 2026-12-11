
#include "Field/FieldTest.h"
#include "Field/FieldSchema.h"
#include "Field/FieldLoader.h"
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
    // GLB loader rejects garbage.
    Renderer::LoadedGlbModel model;
    TEST_EXPECT_FALSE(ctx, Renderer::LoadGlbModel("nope.glb",model));
}
}
