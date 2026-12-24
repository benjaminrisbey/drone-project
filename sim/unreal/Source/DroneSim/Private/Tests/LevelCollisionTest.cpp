// Checks of what the quad hits in a level's own collision (FUnrealSurfaces). Each plays the test
// field in the editor (Play In Editor), an empty level, puts boxes or meshes of its own there, and
// throws the quad at them with FDroneSimulation::Throw: a disarmed quad, given a start and a
// speed, stepped as the game steps it. sim/unreal/README.md says what each test checks.

#include "Components/StaticMeshComponent.h"
#include "CoreMinimal.h"
#include "DroneSimSubsystem.h"
#include "Engine/StaticMesh.h"
#include "Engine/StaticMeshActor.h"
#include "Engine/World.h"
#include "Materials/MaterialInterface.h"
#include "MeshDescription.h"
#include "Misc/AutomationTest.h"
#include "StaticMeshAttributes.h"
#include "UObject/Package.h"
#include "UnrealSurfaces.h"

THIRD_PARTY_INCLUDES_START
#include <fc/quaternion.hpp>
#include <fc/types.hpp>
#include <fc/vec3.hpp>
THIRD_PARTY_INCLUDES_END

#include <optional>

// The editor's own headers. A game built without the editor has no UnrealEd to find them in
// (DroneSim.Build.cs adds it for editor builds only), and couldn't be built while these were
// among the others. Everything that uses them is under the same condition, below.
#if WITH_EDITOR
#include "Editor.h"
#include "Tests/AutomationEditorCommon.h"
#endif

#if WITH_DEV_AUTOMATION_TESTS && WITH_EDITOR

namespace DroneSimLevelCollisionTest {

constexpr const TCHAR* kMap = TEXT("/Game/Maps/TestField");
constexpr float kRadiusM = sim::kQuadRadiusM;

// A gate straight ahead of the pad, of which GateBar and SameContacts place two bars
// (PlaceGateBars): a frame of 15 cm bars round a 2 m opening, its middle 14 m north and 1.15 m up,
// the way through north. Its east bar runs from 1.0 to 1.15 m east and 13.925 to 14.075 m north,
// from the ground to 2.3 m up; its top bar's underside is 2.15 m up.
constexpr float kBarM = 0.15F;
constexpr float kGateNorthM = 14.0F;
constexpr float kGateTopUpM = 2.3F;
constexpr float kBarSouthFaceM = 13.925F;
constexpr float kBarMiddleEastM = 1.075F;
constexpr float kBarEastFaceM = 1.15F;
constexpr float kOpeningEastM = 1.0F;
constexpr float kTopBarUndersideM = 2.15F;
constexpr float kGateMiddleUpM = 1.15F;

UWorld* PlayWorld() {
    return GEditor != nullptr ? GEditor->PlayWorld.Get() : nullptr;
}

UDroneSimSubsystem* Simulation() {
    UWorld* World = PlayWorld();
    return World != nullptr ? World->GetSubsystem<UDroneSimSubsystem>() : nullptr;
}

fc::Vec3 At(float NorthM, float EastM, float UpM) {
    return {.x = NorthM, .y = EastM, .z = -UpM};
}

// Opens the test field and plays it; then runs Setup with the game's world and, a few frames on,
// Check, and ends the game.
void PlayAndCheck(FAutomationTestBase* Test, TFunction<void(UWorld&)> Setup,
                  TFunction<void(UWorld&)> Check) {
    ADD_LATENT_AUTOMATION_COMMAND(FEditorLoadMap(kMap));
    ADD_LATENT_AUTOMATION_COMMAND(FStartPIECommand(false));
    TSharedRef<double> StartS = MakeShared<double>(-1.0);
    TSharedRef<int32> Frames = MakeShared<int32>(0);
    ADD_LATENT_AUTOMATION_COMMAND(FFunctionLatentCommand([=]() {
        if (*StartS < 0.0) {
            *StartS = FPlatformTime::Seconds();
        }
        UDroneSimSubsystem* Sim = Simulation();
        if (Sim == nullptr || !Sim->GetSimulation().HasMap()) {
            if (FPlatformTime::Seconds() - *StartS > 60.0) {
                Test->AddError(TEXT("The test field didn't start playing with its map."));
                return true;
            }
            return false;
        }
        // Things the setup puts in the level are in Unreal's collision a frame or two later.
        ++*Frames;
        if (*Frames == 1) {
            Setup(*PlayWorld());
            return false;
        }
        if (*Frames < 4) {
            return false;
        }
        Check(*PlayWorld());
        return true;
    }));
    ADD_LATENT_AUTOMATION_COMMAND(FEndPlayMapCommand());
    ADD_LATENT_AUTOMATION_COMMAND(FFunctionLatentCommand([]() { return PlayWorld() == nullptr; }));
}

// A box from the engine's 1 m cube, centre CentreM (metres, North-East-Down), sized SizeM along its
// own north, east and up, rolled RollDeg about north.
AStaticMeshActor* PlaceBox(UWorld& World, fc::Vec3 CentreM, FVector SizeM, float RollDeg = 0.0F) {
    UStaticMesh* Cube = LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cube.Cube"));
    const FVector Location(100.0 * CentreM.x, 100.0 * CentreM.y, -100.0 * CentreM.z);
    AStaticMeshActor* Box = World.SpawnActor<AStaticMeshActor>(
        Location, FRotator(0.0, 0.0, RollDeg), FActorSpawnParameters());
    UStaticMeshComponent* Mesh = Box->GetStaticMeshComponent();
    Mesh->SetMobility(EComponentMobility::Movable);
    Mesh->SetStaticMesh(Cube);
    Box->SetActorScale3D(SizeM); // the cube is 1 m a side
    return Box;
}

// The gate's east bar and top bar.
void PlaceGateBars(UWorld& World) {
    PlaceBox(World, At(kGateNorthM, kBarMiddleEastM, kGateTopUpM / 2.0F),
             FVector(kBarM, kBarM, kGateTopUpM));
    PlaceBox(World, At(kGateNorthM, 0.0F, kTopBarUndersideM + (kBarM / 2.0F)),
             FVector(kBarM, 2.0 * kBarEastFaceM, kBarM));
}

} // namespace DroneSimLevelCollisionTest

using namespace DroneSimLevelCollisionTest;

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FGateBarTest, "DroneSim.LevelCollision.GateBar",
                                 EAutomationTestFlags::EditorContext |
                                     EAutomationTestFlags::EngineFilter)

bool FGateBarTest::RunTest(const FString& Parameters) {
    PlayAndCheck(this, PlaceGateBars, [this](UWorld& World) {
        const FUnrealSurfaces Level(World);
        // Level with the gate's middle, 20 cm short of touching its east bar, flying north, for
        // 0.3 s: it falls less than 45 cm, well clear of the ground. However hard it hits, the bar
        // sends 30 % of the quad's speed back (sim::kRestitution), so 0.3 s after the throw the
        // quad is 0.3 x 2 m/s x 0.2 s = 12 cm back from touching the bar at 2 m/s, and
        // 0.3 x 4 m/s x 0.25 s = 30 cm at 4 m/s. Only the hit at 4 m/s is over
        // sim::kHardHitSpeedMps, and would have crashed a real quad.
        const float TouchingM = kBarSouthFaceM - kRadiusM;
        const fc::Vec3 Start = At(TouchingM - 0.2F, kBarMiddleEastM, kGateMiddleUpM);
        for (const float SpeedMps : {2.0F, 4.0F}) {
            const fc::Vec3 Velocity{.x = SpeedMps, .y = 0.0F, .z = 0.0F};
            std::optional<sim::HardHit> Hit;
            const sim::QuadState Thrown =
                FDroneSimulation::Throw(Level, Start, Velocity, 0.3F, 0.0F, &Hit);
            const FString Speed = FString::Printf(TEXT("at %.0f m/s"), SpeedMps);
            TestEqual(TEXT("The bar reports a hard hit only over 3 m/s ") + Speed, Hit.has_value(),
                      SpeedMps > sim::kHardHitSpeedMps);
            if (Hit) {
                TestTrue(TEXT("It reports hitting a surface ") + Speed,
                         Hit->what == sim::HardHit::What::Surface);
                TestNearlyEqual(TEXT("It reports the speed the bar was hit at ") + Speed,
                                Hit->speed_mps, SpeedMps, 0.05F);
            }
            const float BackM = sim::kRestitution * SpeedMps * (0.3F - (0.2F / SpeedMps));
            TestNearlyEqual(TEXT("The bar bounces the quad back ") + Speed, Thrown.position_m.x,
                            TouchingM - BackM, 0.02F);
            TestNearlyEqual(TEXT("It flies back south at 30 % of its speed ") + Speed,
                            Thrown.velocity_mps.x, -sim::kRestitution * SpeedMps, 0.05F);
            TestNearlyEqual(TEXT("It's still over the bar's middle ") + Speed, Thrown.position_m.y,
                            kBarMiddleEastM, 0.001F);
        }
    });
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FSameContactsTest, "DroneSim.LevelCollision.SameContacts",
                                 EAutomationTestFlags::EditorContext |
                                     EAutomationTestFlags::EngineFilter)

bool FSameContactsTest::RunTest(const FString& Parameters) {
    PlayAndCheck(this, PlaceGateBars, [this](UWorld& World) {
        const FUnrealSurfaces Level(World);
        // A ball whose centre is GapM out from a face overlaps it by its radius less the gap, and
        // the way out is straight out from the face. Off an edge, the centre GapM from it along
        // the diagonal, the same along the diagonal.
        struct FPlace {
            const TCHAR* What;
            fc::Vec3 Centre;
            float GapM;
            fc::Vec3 WayOut; // North-East-Down
        };
        const float Diagonal = 1.0F / FMath::Sqrt(2.0F);
        TArray<FPlace> Places;
        for (const float GapM : {0.03F, 0.08F, 0.12F}) {
            Places.Add({TEXT("south of the east bar"),
                        At(kBarSouthFaceM - GapM, kBarMiddleEastM, kGateMiddleUpM), GapM,
                        fc::Vec3{.x = -1.0F, .y = 0.0F, .z = 0.0F}});
            Places.Add({TEXT("east of the east bar"),
                        At(kGateNorthM, kBarEastFaceM + GapM, kGateMiddleUpM), GapM,
                        fc::Vec3{.x = 0.0F, .y = 1.0F, .z = 0.0F}});
            Places.Add({TEXT("in the opening, by the east bar"),
                        At(kGateNorthM, kOpeningEastM - GapM, kGateMiddleUpM), GapM,
                        fc::Vec3{.x = 0.0F, .y = -1.0F, .z = 0.0F}});
            Places.Add({TEXT("under the top bar"), At(kGateNorthM, 0.0F, kTopBarUndersideM - GapM),
                        GapM, fc::Vec3{.x = 0.0F, .y = 0.0F, .z = 1.0F}});
            Places.Add({TEXT("off the east bar's south-east edge"),
                        At(kBarSouthFaceM - (GapM * Diagonal), kBarEastFaceM + (GapM * Diagonal),
                           kGateMiddleUpM),
                        GapM, fc::Vec3{.x = -Diagonal, .y = Diagonal, .z = 0.0F}});
        }
        for (const FPlace& Place : Places) {
            const std::optional<sim::Contact> Contact =
                Level.deepest_contact(Place.Centre, kRadiusM);
            const FString Where = FString::Printf(TEXT(" %s, at (%.3f, %.3f, %.3f) m"), Place.What,
                                                  Place.Centre.x, Place.Centre.y, Place.Centre.z);
            if (!TestTrue(TEXT("Unreal's collision touches the gate") + Where,
                          Contact.has_value())) {
                continue;
            }
            TestNearlyEqual(TEXT("The overlap is the radius less the gap") + Where,
                            Contact->depth_m, kRadiusM - Place.GapM, 0.003F);
            TestTrue(FString::Printf(TEXT("The way out is straight out%s: (%.3f, %.3f, %.3f), "
                                          "not (%.3f, %.3f, %.3f)"),
                                     *Where, Contact->normal.x, Contact->normal.y,
                                     Contact->normal.z, Place.WayOut.x, Place.WayOut.y,
                                     Place.WayOut.z),
                     fc::dot(Contact->normal, Place.WayOut) > 0.995F);
        }
        TestFalse(TEXT("1 cm clear of the east bar, nothing touches the ball"),
                  Level
                      .deepest_contact(
                          At(kBarSouthFaceM - kRadiusM - 0.01F, kBarMiddleEastM, kGateMiddleUpM),
                          kRadiusM)
                      .has_value());
    });
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFloorsTest, "DroneSim.LevelCollision.Floors",
                                 EAutomationTestFlags::EditorContext |
                                     EAutomationTestFlags::EngineFilter)

bool FFloorsTest::RunTest(const FString& Parameters) {
    // 4 x 4 m roofs, 20 cm thick, their middles 3 m up, 40 m north-west of the pad.
    const FVector Roof(4.0, 4.0, 0.2);
    const fc::Vec3 FlatAt = At(40.0F, -40.0F, 3.0F);
    const fc::Vec3 SlopeAt = At(40.0F, -30.0F, 3.0F);
    const fc::Vec3 IgnoredAt = At(40.0F, -20.0F, 3.0F);
    constexpr float kSlopeDeg = 30.0F;
    constexpr float kFlatTopUpM = 3.1F;
    const auto Setup = [=](UWorld& World) {
        PlaceBox(World, FlatAt, Roof);
        PlaceBox(World, SlopeAt, Roof, kSlopeDeg);
        AStaticMeshActor* Ignored = PlaceBox(World, IgnoredAt, Roof);
        Ignored->GetStaticMeshComponent()->SetCollisionResponseToChannel(ECC_Drone, ECR_Ignore);
    };
    PlayAndCheck(this, Setup, [=, this](UWorld& World) {
        const FUnrealSurfaces Level(World);
        const fc::Vec3 Still{};

        // Dropped from 30 cm above the flat roof: it bounces, then rests, level, just above the
        // roof.
        const fc::Vec3 OverFlat = At(FlatAt.x, FlatAt.y, kFlatTopUpM + 0.3F);
        std::optional<sim::HardHit> LandedHit;
        const sim::QuadState Landed =
            FDroneSimulation::Throw(Level, OverFlat, Still, 2.0F, 0.0F, &LandedHit);
        TestFalse(TEXT("Dropped gently onto a roof, the quad doesn't hit it hard"),
                  LandedHit.has_value());
        TestTrue(TEXT("It rests on the roof"), Landed.on_ground);
        TestNearlyEqual(TEXT("It rests on the roof's top, 1 mm above it"), -Landed.position_m.z,
                        kFlatTopUpM + FUnrealSurfaces::FloorGapM, 0.002F);
        TestNearlyEqual(TEXT("It rests level"), fc::tilt_rad(Landed.attitude), 0.0F, 1e-4F);

        // Dropped from 2 m above it: slowed a little by drag, it meets the roof at 6.17 m/s, which
        // would have crashed a real quad, and is reported as a hard hit on a floor. It bounces,
        // and comes to rest on the roof.
        const fc::Vec3 HighOverFlat = At(FlatAt.x, FlatAt.y, kFlatTopUpM + 2.0F);
        std::optional<sim::HardHit> FallenHit;
        const sim::QuadState Fallen =
            FDroneSimulation::Throw(Level, HighOverFlat, Still, 2.0F, 0.0F, &FallenHit);
        if (TestTrue(TEXT("Dropped onto a roof from 2 m, the quad hits it hard"),
                     FallenHit.has_value())) {
            TestTrue(TEXT("It hits a floor"), FallenHit->what == sim::HardHit::What::Floor);
            TestNearlyEqual(TEXT("It hits it at 6.17 m/s"), FallenHit->speed_mps, 6.17F, 0.05F);
        }
        TestTrue(TEXT("It comes to rest on the roof"), Fallen.on_ground);
        TestNearlyEqual(TEXT("It rests on the roof's top"), -Fallen.position_m.z,
                        kFlatTopUpM + FUnrealSurfaces::FloorGapM, 0.002F);

        // Dropped onto the middle of the sloping roof: it bounces off along the roof's way out,
        // which leans down the slope, so it lands a few centimetres down it (about 6). Then it sits
        // there, without sliding off.
        const float SlopeTopUpM =
            -SlopeAt.z + (0.1F / FMath::Cos(FMath::DegreesToRadians(kSlopeDeg)));
        const fc::Vec3 OverSlope = At(SlopeAt.x, SlopeAt.y, SlopeTopUpM + 0.3F);
        const sim::QuadState OnSlope = FDroneSimulation::Throw(Level, OverSlope, Still, 1.0F);
        std::optional<sim::HardHit> SlopeHit;
        const sim::QuadState StillOnSlope =
            FDroneSimulation::Throw(Level, OverSlope, Still, 3.0F, 0.0F, &SlopeHit);
        TestFalse(TEXT("Dropped gently onto a sloping roof, the quad doesn't hit it hard"),
                  SlopeHit.has_value());
        TestTrue(TEXT("It rests on the sloping roof"), StillOnSlope.on_ground);
        TestTrue(TEXT("It stays on the sloping roof, well above the ground"),
                 -StillOnSlope.position_m.z > SlopeTopUpM - 0.2F);
        TestNearlyEqual(TEXT("It doesn't move north: the slope leans east and west"),
                        StillOnSlope.position_m.x, OverSlope.x, 0.001F);
        TestNearlyEqual(TEXT("It bounces only a few centimetres down the slope"),
                        StillOnSlope.position_m.y, OverSlope.y, 0.1F);
        TestNearlyEqual(TEXT("It doesn't slide between 1 s and 3 s"), StillOnSlope.position_m.y,
                        OnSlope.position_m.y, 0.001F);
        TestNearlyEqual(TEXT("It doesn't sink or rise between 1 s and 3 s"),
                        StillOnSlope.position_m.z, OnSlope.position_m.z, 0.001F);

        // Dropped onto the box that ignores the Drone channel: it falls through, to the ground.
        const fc::Vec3 OverIgnored = At(IgnoredAt.x, IgnoredAt.y, kFlatTopUpM + 0.3F);
        const sim::QuadState Through = FDroneSimulation::Throw(Level, OverIgnored, Still, 2.0F);
        TestTrue(TEXT("The quad falls through a box that ignores the Drone channel"),
                 -Through.position_m.z < 0.05F);
    });
    return true;
}

namespace DroneSimLevelCollisionTest {

// What Plants makes and places, named so SortMeshes knows them by their paths.
constexpr const TCHAR* kTestTree = TEXT("DroneTestTree");
constexpr const TCHAR* kTestBush = TEXT("DroneTestBush");
constexpr const TCHAR* kTestGrass = TEXT("DroneTestGrass");

// The triangles in a material slot of a mesh the test makes: three corners each, in the mesh's own
// frame (centimetres), and each triangle's way out.
struct FTestPart {
    FName Slot;
    TArray<FVector3f> Corners;
    TArray<FVector3f> Normals;
};

// Adds a box from Low to High to Part, its faces' ways out outwards. Open leaves off its ends, its
// faces across Z, as a tree's branches are left open.
void AddBox(FTestPart& Part, const FVector3f& Low, const FVector3f& High, bool bOpen = false) {
    const auto Face = [&Part](const FVector3f& A, const FVector3f& B, const FVector3f& C,
                              const FVector3f& D, const FVector3f& Out) {
        Part.Corners.Append({A, B, C, A, C, D});
        Part.Normals.Append({Out, Out});
    };
    const FVector3f& L = Low;
    const FVector3f& H = High;
    Face({L.X, L.Y, L.Z}, {L.X, H.Y, L.Z}, {L.X, H.Y, H.Z}, {L.X, L.Y, H.Z}, {-1.0F, 0.0F, 0.0F});
    Face({H.X, L.Y, L.Z}, {H.X, L.Y, H.Z}, {H.X, H.Y, H.Z}, {H.X, H.Y, L.Z}, {1.0F, 0.0F, 0.0F});
    Face({L.X, L.Y, L.Z}, {L.X, L.Y, H.Z}, {H.X, L.Y, H.Z}, {H.X, L.Y, L.Z}, {0.0F, -1.0F, 0.0F});
    Face({L.X, H.Y, L.Z}, {H.X, H.Y, L.Z}, {H.X, H.Y, H.Z}, {L.X, H.Y, H.Z}, {0.0F, 1.0F, 0.0F});
    if (!bOpen) {
        Face({L.X, L.Y, L.Z}, {H.X, L.Y, L.Z}, {H.X, H.Y, L.Z}, {L.X, H.Y, L.Z},
             {0.0F, 0.0F, -1.0F});
        Face({L.X, L.Y, H.Z}, {L.X, H.Y, H.Z}, {H.X, H.Y, H.Z}, {H.X, L.Y, H.Z},
             {0.0F, 0.0F, 1.0F});
    }
}

// Adds level sheets over the box from Low to High to Part, one every 25 cm from its bottom to its
// top: leaves in every cell they're counted in (FLevelTrees::kLeafCellCm), so inside the box
// they're as thick as foliage gets.
void AddSheets(FTestPart& Part, const FVector3f& Low, const FVector3f& High) {
    for (float Z = Low.Z; Z <= High.Z + 0.01F; Z += FLevelTrees::kLeafCellCm) {
        const FVector3f A(Low.X, Low.Y, Z);
        const FVector3f B(High.X, Low.Y, Z);
        const FVector3f C(High.X, High.Y, Z);
        const FVector3f D(Low.X, High.Y, Z);
        Part.Corners.Append({A, B, C, A, C, D});
        Part.Normals.Append({FVector3f::UpVector, FVector3f::UpVector});
    }
}

// A mesh of Parts, a material slot each, all drawn with the engine's grid material, which is
// opaque and one-sided: only a slot's name can say it's leaves.
UStaticMesh* MakeMesh(const TCHAR* Name, const TArray<FTestPart>& Parts) {
    UMaterialInterface* Grid = LoadObject<UMaterialInterface>(
        nullptr, TEXT("/Engine/EngineMaterials/WorldGridMaterial.WorldGridMaterial"));
    UStaticMesh* Mesh = NewObject<UStaticMesh>(
        GetTransientPackage(),
        MakeUniqueObjectName(GetTransientPackage(), UStaticMesh::StaticClass(), FName(Name)));
    FMeshDescription Description;
    FStaticMeshAttributes Attributes(Description);
    Attributes.Register();
    const TVertexAttributesRef<FVector3f> Positions = Attributes.GetVertexPositions();
    const TVertexInstanceAttributesRef<FVector3f> Normals = Attributes.GetVertexInstanceNormals();
    const TPolygonGroupAttributesRef<FName> Slots = Attributes.GetPolygonGroupMaterialSlotNames();
    for (const FTestPart& Part : Parts) {
        const FPolygonGroupID Group = Description.CreatePolygonGroup();
        Slots[Group] = Part.Slot;
        for (int32 Triangle = 0; Triangle < Part.Normals.Num(); ++Triangle) {
            TArray<FVertexInstanceID, TFixedAllocator<3>> Corners;
            for (int32 Corner = 0; Corner < 3; ++Corner) {
                const FVertexID Vertex = Description.CreateVertex();
                Positions[Vertex] = Part.Corners[(3 * Triangle) + Corner];
                const FVertexInstanceID Instance = Description.CreateVertexInstance(Vertex);
                Normals[Instance] = Part.Normals[Triangle];
                Corners.Add(Instance);
            }
            Description.CreateTriangle(Group, Corners);
        }
        Mesh->GetStaticMaterials().Add(FStaticMaterial(Grid, Part.Slot, Part.Slot));
    }
    UStaticMesh::FBuildMeshDescriptionsParams Params;
    Params.bMarkPackageDirty = false;
    Params.bBuildSimpleCollision = false;
    Params.bCommitMeshDescription = false;
    Params.bFastBuild = true;
    Params.bAllowCpuAccess = true;
    Mesh->BuildFromMeshDescriptions({&Description}, Params);
    return Mesh;
}

// Mesh placed with its pivot at FootCm (Unreal's centimetres), as the level's own meshes are: it
// blocks the Drone channel until it's sorted.
AStaticMeshActor* PlaceTestMesh(UWorld& World, UStaticMesh* Mesh, const FVector& FootCm) {
    AStaticMeshActor* Actor =
        World.SpawnActor<AStaticMeshActor>(FootCm, FRotator::ZeroRotator, FActorSpawnParameters());
    UStaticMeshComponent* Component = Actor->GetStaticMeshComponent();
    Component->SetMobility(EComponentMobility::Movable);
    Component->SetStaticMesh(Mesh);
    return Actor;
}

// The quad thrown from Start at Velocity for Seconds (FDroneSimulation::Throw): where it ends,
// and the farthest it got from Start along Way, a unit vector, looked at every 10 ms.
struct FThrown {
    sim::QuadState End;
    float FarthestM = 0.0F;
};

FThrown ThrowAlong(const sim::Surfaces& Surfaces, fc::Vec3 Start, fc::Vec3 Velocity, float Seconds,
                   fc::Vec3 Way) {
    FThrown Thrown;
    const int32 Looks = FMath::RoundToInt32(Seconds / 0.01F);
    for (int32 Look = 1; Look <= Looks; ++Look) {
        Thrown.End = FDroneSimulation::Throw(Surfaces, Start, Velocity, 0.01F * Look);
        Thrown.FarthestM =
            FMath::Max(Thrown.FarthestM, fc::dot(Thrown.End.position_m - Start, Way));
    }
    return Thrown;
}

} // namespace DroneSimLevelCollisionTest

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FPlantsTest, "DroneSim.LevelCollision.Plants",
                                 EAutomationTestFlags::EditorContext |
                                     EAutomationTestFlags::EngineFilter)

bool FPlantsTest::RunTest(const FString& Parameters) {
    // 40 m north and 30 m west of the pad, a tree: its trunk ("Bark") a post 20 cm square and 11 m
    // tall; its crown ("Leaves") level sheets 25 cm apart, 4 m square round the trunk, from 8 m up
    // to 11 m; and two sticks 2 cm square ("Bark" too), 1 m east of the trunk: one standing 2 m
    // tall from the ground, well below the crown, the other 2 m long among the leaves, open-ended
    // as a twig is. 10 m east of the tree, a patch of grass, and 10 m west of it a bush: sheets
    // 1 m north to south, 2 m east to west, from 1 m up to 3 m.
    const FVector TreeAt(4000.0, -3000.0, 0.0);
    const FVector BushAt(4000.0, -4000.0, 0.0);
    const FVector GrassAt(4000.0, -2000.0, 0.0);
    using FPiece = TWeakObjectPtr<AStaticMeshActor>;
    TSharedRef<TArray<FPiece>> Pieces = MakeShared<TArray<FPiece>>();
    TSharedRef<TUniquePtr<FUnrealSurfaces>> Sorting = MakeShared<TUniquePtr<FUnrealSurfaces>>();
    const auto Setup = [=](UWorld& World) {
        FTestPart Bark{.Slot = TEXT("Bark")};
        AddBox(Bark, {-10.0F, -10.0F, 0.0F}, {10.0F, 10.0F, 1100.0F});
        AddBox(Bark, {-1.0F, 99.0F, 0.0F}, {1.0F, 101.0F, 200.0F});
        AddBox(Bark, {-1.0F, 99.0F, 850.0F}, {1.0F, 101.0F, 1050.0F}, /*bOpen=*/true);
        FTestPart Crown{.Slot = TEXT("Leaves")};
        AddSheets(Crown, {-200.0F, -200.0F, 800.0F}, {200.0F, 200.0F, 1100.0F});
        FTestPart Bush{.Slot = TEXT("Leaves")};
        AddSheets(Bush, {-50.0F, -100.0F, 100.0F}, {50.0F, 100.0F, 300.0F});
        FTestPart Grass{.Slot = TEXT("Grass")};
        AddSheets(Grass, {-50.0F, -100.0F, 100.0F}, {50.0F, 100.0F, 300.0F});
        Pieces->Add(PlaceTestMesh(World, MakeMesh(kTestTree, {Bark, Crown}), TreeAt));
        Pieces->Add(PlaceTestMesh(World, MakeMesh(kTestBush, {Bush}), BushAt));
        Pieces->Add(PlaceTestMesh(World, MakeMesh(kTestGrass, {Grass}), GrassAt));
        *Sorting = MakeUnique<FUnrealSurfaces>(World);
        (*Sorting)->Trees().SortMeshes(World, {.FlyThrough = {kTestGrass},
                                               .Trees = {kTestTree},
                                               .Plants = {kTestBush},
                                               .LeafMaterials = {TEXT("Leaves")}});
    };
    PlayAndCheck(this, Setup, [=, this](UWorld& World) {
        if (!TestEqual(TEXT("The test's tree, bush and grass are there"), Pieces->Num(), 3) ||
            !TestTrue(TEXT("The test's tree, bush and grass are still there"),
                      (*Pieces)[0].IsValid() && (*Pieces)[1].IsValid() && (*Pieces)[2].IsValid() &&
                          Sorting->IsValid())) {
            return;
        }
        const FUnrealSurfaces& Level = **Sorting;
        // The level with nothing sorted: no wood, no foliage, and the tree, bush and grass already
        // ignoring the Drone channel.
        const FUnrealSurfaces Bare(World);
        const FLevelTrees::FSorted& Sorted = Level.Trees().Sorted();
        TestEqual(TEXT("SortMeshes found the grass to fly through"), Sorted.FlownThrough, 1);
        TestEqual(TEXT("SortMeshes found the tree"), Sorted.Trees, 1);
        TestEqual(TEXT("SortMeshes found the bush"), Sorted.Plants, 1);
        TestEqual(TEXT("The tree's wood to hit is its trunk and its stick, 12 triangles each"),
                  Sorted.WoodTriangles, 24);
        TestEqual(TEXT("The twig among its leaves is left to them, all 8 of its triangles"),
                  Sorted.Twigs, 8);
        TestEqual(TEXT("The tree's leaves and the bush are foliage, the grass not"),
                  Sorted.LeafMeshes, 2);
        for (const FPiece& Piece : *Pieces) {
            TestTrue(FString::Printf(TEXT("SortMeshes sets %s to ignore the Drone channel"),
                                     *Piece->GetStaticMeshComponent()->GetStaticMesh()->GetName()),
                     Piece->GetStaticMeshComponent()->GetCollisionResponseToChannel(ECC_Drone) ==
                         ECR_Ignore);
        }
        TestTrue(
            TEXT("The tree's leaves are foliage"),
            Level.Trees().HasFoliageOf(*(*Pieces)[0]->GetStaticMeshComponent()->GetStaticMesh()));
        TestFalse(
            TEXT("The grass isn't"),
            Level.Trees().HasFoliageOf(*(*Pieces)[2]->GetStaticMeshComponent()->GetStaticMesh()));

        // Beside the trunk, 3 cm into its south face, 1.5 m up: that deep, the way out due south.
        const float TouchingM = 40.0F - 0.1F - kRadiusM;
        const std::optional<sim::Contact> Into =
            Level.deepest_contact(At(TouchingM + 0.03F, -30.0F, 1.5F), kRadiusM);
        if (TestTrue(TEXT("The trunk touches the ball beside it"), Into.has_value())) {
            TestNearlyEqual(TEXT("As deep as the ball is into it"), Into->depth_m, 0.03F, 1e-4F);
            TestTrue(FString::Printf(TEXT("The way out is due south: (%.4f, %.4f, %.4f)"),
                                     Into->normal.x, Into->normal.y, Into->normal.z),
                     Into->normal.x < -0.9999F);
        }
        TestFalse(TEXT("3 cm clear of the trunk, nothing touches the ball"),
                  Level.deepest_contact(At(TouchingM - 0.03F, -30.0F, 1.5F), kRadiusM).has_value());

        // Thrown north at the trunk, 4 m up, from 30 cm short of touching it, at 3 m/s, rising at
        // first as much as it falls on the way: it's stopped or bounces off, never getting through,
        // and ends no more than half a metre back. Thrown the same way 1 m to its west, it flies
        // on past. Then the same at the stick, 1 m up, and at the twig, 9.5 m up among the leaves,
        // which it goes through.
        constexpr float kTrunkFaceM = 39.9F; // the trunk's south face, and the sticks'
        constexpr float kStickFaceM = 39.99F;
        const fc::Vec3 North{.x = 1.0F, .y = 0.0F, .z = 0.0F};
        const fc::Vec3 Thrown{.x = 3.0F, .y = 0.0F, .z = -0.5F * 9.81F * (0.3F / 3.0F)};
        const auto ThrowAt = [&](const sim::Surfaces& Surfaces, float FaceM, float EastM,
                                 float UpM) {
            return ThrowAlong(Surfaces, At(FaceM - kRadiusM - 0.3F, EastM, UpM), Thrown, 0.5F,
                              North);
        };
        const auto StopsIt = [&](const TCHAR* What, float FaceM, const FThrown& Hit) {
            const float TouchesAtM = FaceM - kRadiusM;
            TestTrue(FString::Printf(TEXT("Thrown at the %s, the quad never gets past touching "
                                          "it: %.3f m on from its start, touching at 0.3 m"),
                                     What, Hit.FarthestM),
                     Hit.FarthestM < 0.3F + 0.005F);
            TestTrue(FString::Printf(TEXT("It ends no more than 0.5 m back from touching the %s: "
                                          "%.3f m"),
                                     What, TouchesAtM - Hit.End.position_m.x),
                     Hit.End.position_m.x > TouchesAtM - 0.5F);
        };
        StopsIt(TEXT("trunk"), kTrunkFaceM, ThrowAt(Level, kTrunkFaceM, -30.0F, 4.0F));
        const FThrown Beside = ThrowAt(Level, kTrunkFaceM, -31.0F, 4.0F);
        TestTrue(FString::Printf(TEXT("Thrown 1 m beside the trunk, it flies on past it, %.2f m "
                                      "north of its axis"),
                                 Beside.End.position_m.x - 40.0F),
                 Beside.End.position_m.x > 40.3F);
        StopsIt(TEXT("stick"), kStickFaceM, ThrowAt(Level, kStickFaceM, -29.0F, 1.0F));
        const FThrown Twig = ThrowAt(Level, kStickFaceM, -29.0F, 9.5F);
        TestTrue(FString::Printf(TEXT("Thrown at the twig among the leaves, it goes through it, "
                                      "its middle %.2f m past the twig's far side"),
                                 Twig.End.position_m.x - 40.01F),
                 Twig.FarthestM > 0.3F + (2.0F * kRadiusM) + 0.02F + 0.05F);
        TestTrue(TEXT("Nothing of the twig touches the ball"),
                 !Level.deepest_contact(At(40.0F - kRadiusM, -29.0F, 9.5F), kRadiusM));

        // The leaves: inside the crown, foliage as thick as it gets; none 4 m north of the trunk,
        // 2 m out from the crown, nor under the crown. Dropped from 1 m above the crown, 1 m north
        // and 1 m west of the trunk, for 1.5 s: the quad has come out of the bottom of the leaves
        // still falling, having hit nothing, where without them it would be 1 m lower or more.
        const float InCrown = Level.foliage(At(41.0F, -31.0F, 9.5F), kRadiusM);
        TestTrue(FString::Printf(TEXT("Inside the crown the foliage is as thick as it gets: %.3f"),
                                 InCrown),
                 InCrown > 0.95F);
        TestEqual(TEXT("None 2 m out from the crown"),
                  Level.foliage(At(44.0F, -31.0F, 9.5F), kRadiusM), 0.0F);
        TestEqual(TEXT("None under it"), Level.foliage(At(41.0F, -31.0F, 4.0F), kRadiusM), 0.0F);
        const fc::Vec3 Still{};
        const fc::Vec3 OverCrown = At(41.0F, -31.0F, 12.0F);
        std::optional<sim::HardHit> DroppedHit;
        const sim::QuadState Dropped =
            FDroneSimulation::Throw(Level, OverCrown, Still, 1.5F, 0.0F, &DroppedHit);
        const sim::QuadState Falling = FDroneSimulation::Throw(Bare, OverCrown, Still, 1.5F);
        TestTrue(FString::Printf(TEXT("Dropped through the leaves, the quad comes out below them: "
                                      "%.2f m up, falling at %.2f m/s"),
                                 -Dropped.position_m.z, Dropped.velocity_mps.z),
                 -Dropped.position_m.z < 7.3F && -Dropped.position_m.z > 0.5F &&
                     Dropped.velocity_mps.z > 2.0F);
        TestFalse(TEXT("Nothing in the leaves hits it hard"), DroppedHit.has_value());
        TestTrue(FString::Printf(TEXT("The leaves slow it: without them it's %.2f m lower"),
                                 Falling.position_m.z - Dropped.position_m.z),
                 Falling.position_m.z - Dropped.position_m.z > 1.0F);

        // The bush: foliage as thick inside it. Thrown north through it, 2.5 m up, from 1 m short
        // of it, at 6 m/s for 0.5 s: the quad comes out the far side, having hit nothing, slower
        // than through the open.
        const float InBush = Level.foliage(At(40.0F, -40.0F, 2.0F), kRadiusM);
        TestTrue(FString::Printf(TEXT("Inside the bush the foliage is as thick: %.3f"), InBush),
                 InBush > 0.95F);
        const fc::Vec3 Fast{.x = 6.0F, .y = 0.0F, .z = 0.0F};
        const fc::Vec3 ShortOfBush = At(38.5F, -40.0F, 2.5F);
        std::optional<sim::HardHit> BushHit;
        const sim::QuadState ThroughBush =
            FDroneSimulation::Throw(Level, ShortOfBush, Fast, 0.5F, 0.0F, &BushHit);
        const sim::QuadState PastBush = FDroneSimulation::Throw(Bare, ShortOfBush, Fast, 0.5F);
        TestTrue(FString::Printf(TEXT("Thrown through the bush, the quad comes out the far side, "
                                      "%.2f m past it"),
                                 ThroughBush.position_m.x - 40.5F),
                 ThroughBush.position_m.x > 40.5F + kRadiusM);
        TestFalse(TEXT("Nothing in the bush hits it hard"), BushHit.has_value());
        TestTrue(FString::Printf(TEXT("The bush slows it: %.2f m/s, %.2f m/s through the open"),
                                 ThroughBush.velocity_mps.x, PastBush.velocity_mps.x),
                 ThroughBush.velocity_mps.x < PastBush.velocity_mps.x - 0.5F);

        // The grass: no foliage in it, and the quad thrown through it goes as through the open.
        TestEqual(TEXT("No foliage in the grass"), Level.foliage(At(40.0F, -20.0F, 2.0F), kRadiusM),
                  0.0F);
        const fc::Vec3 ShortOfGrass = At(38.5F, -20.0F, 2.5F);
        const sim::QuadState ThroughGrass =
            FDroneSimulation::Throw(Level, ShortOfGrass, Fast, 0.5F);
        const sim::QuadState PastGrass = FDroneSimulation::Throw(Bare, ShortOfGrass, Fast, 0.5F);
        TestTrue(TEXT("Thrown through the grass, the quad goes as through the open"),
                 ThroughGrass.position_m.x == PastGrass.position_m.x &&
                     ThroughGrass.position_m.z == PastGrass.position_m.z &&
                     ThroughGrass.velocity_mps.x == PastGrass.velocity_mps.x);
    });
    return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS && WITH_EDITOR
