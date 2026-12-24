// Checks of the Arena (Content/Maps/Arena), the game's one level: Epic's Paragon sample
// scene on water, with its own collision, its plants and trees sorted as play begins
// (ADroneMapCollision, FLevelTrees::SortMeshes). Each plays it in the editor (Play In Editor).
// The Paragon pack isn't in Git (Content/ThirdParty/README.md): without it, the checks are skipped
// with a warning. sim/unreal/README.md says what each test checks.

#include "CollisionQueryParams.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/StaticMeshComponent.h"
#include "CoreMinimal.h"
#include "DroneSimSubsystem.h"
#include "Engine/OverlapResult.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "Materials/MaterialInterface.h"
#include "Misc/AutomationTest.h"
#include "Misc/PackageName.h"
#include "UnrealSurfaces.h"

THIRD_PARTY_INCLUDES_START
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

namespace DroneSimArenaTest {

constexpr const TCHAR* kMap = TEXT("/Game/Maps/Arena");
// The sample scene: the level is there only with the pack.
constexpr const TCHAR* kPackPiece = TEXT("/Game/ThirdParty/Paragon/SampleMap/ParagonSample");
// The scene's trees: Kite Demo's hill trees, Scots pines, stumps and fallen logs, and Paragon's
// flowering tree, a great flower on a stalk.
constexpr const TCHAR* kHillTree = TEXT("HillTree_Tall_02");
constexpr const TCHAR* kTallPine = TEXT("ScotsPineTall_01");
constexpr const TCHAR* kPine = TEXT("ScotsPine_01");
constexpr const TCHAR* kStump = TEXT("Tree_Stump_01");
constexpr const TCHAR* kLog = TEXT("SM_Vegetation_Debris_002");
constexpr const TCHAR* kFlowerTree = TEXT("SM_FlowerTree_01");
constexpr const TCHAR* kTrees[] = {kHillTree, kTallPine, kPine, kStump, kLog, kFlowerTree};
// Points along the middle of a log, in its mesh's own frame (centimetres): it lies along X.
const FVector kLogMiddle[] = {
    {-15.0, 2.0, 19.0}, {15.0, 2.0, 20.0}, {45.0, -1.0, 17.0}, {75.0, -1.0, 15.0}};
// Their bark, by a piece of its materials' names: the pines' and hill trees' branches (their
// trunks too), the stumps', the logs', the flowering tree's stalk.
constexpr const TCHAR* kBarks[] = {TEXT("Branches"), TEXT("Stump"), TEXT("Debris"), TEXT("Bark")};
// Kite Demo's plants: foliage, but for the grass and the dead leaves, flown through.
constexpr const TCHAR* kFoliagePlants[] = {TEXT("SM_Heather_Mesh_Clumps2"), TEXT("SM_Fern_01"),
                                           TEXT("BogMyrtleBush_01"), TEXT("SM_FieldScabious_01")};
constexpr const TCHAR* kFlownThrough[] = {TEXT("SM_FieldGrass_01"), TEXT("SM_DeadLeaves_Flat")};
// Kite Demo's foliage: ferns, grass, heather, flowers, bushes, dead leaves.
constexpr const TCHAR* kFoliage = TEXT("/KiteDemo/Environments/Foliage/");
// The water, which the flat ground is: 71 cm below the scene's origin, lowered 84.68 cm with it.
constexpr float kWaterDepthM = 1.5568F;
constexpr float kNearM = 0.02F;
// The scene's sky floor, which the Arena's water covers out to the foot of the floor's rim.
const FVector kSkyFloorMiddleCm(9.088, 0.0, 0.0);
constexpr double kSkyFloorRimCm = 166710.0;

UWorld* PlayWorld() {
    return GEditor != nullptr ? GEditor->PlayWorld.Get() : nullptr;
}

UDroneSimSubsystem* Simulation() {
    UWorld* World = PlayWorld();
    return World != nullptr ? World->GetSubsystem<UDroneSimSubsystem>() : nullptr;
}

bool HasPack(FAutomationTestBase& Test) {
    if (FPackageName::DoesPackageExist(kMap) && FPackageName::DoesPackageExist(kPackPiece)) {
        return true;
    }
    Test.AddWarning(
        TEXT("Skipped: no Arena level, or the Paragon pack isn't in Content/ThirdParty."));
    return false;
}

// Opens the Arena and plays it; once the simulation has the level's collision and has run for
// WaitS seconds, runs Check with the game's world, and ends the game.
void PlayAndCheck(FAutomationTestBase* Test, double WaitS, TFunction<void(UWorld&)> Check) {
    ADD_LATENT_AUTOMATION_COMMAND(FEditorLoadMap(kMap));
    ADD_LATENT_AUTOMATION_COMMAND(FStartPIECommand(false));
    TSharedRef<double> StartS = MakeShared<double>(-1.0);
    TSharedRef<double> ReadyS = MakeShared<double>(-1.0);
    ADD_LATENT_AUTOMATION_COMMAND(FFunctionLatentCommand([=]() {
        const double Now = FPlatformTime::Seconds();
        if (*StartS < 0.0) {
            *StartS = Now;
        }
        UDroneSimSubsystem* Sim = Simulation();
        if (Sim == nullptr || !Sim->GetSimulation().HasMap()) {
            if (Now - *StartS > 180.0) {
                Test->AddError(TEXT("The Arena didn't start playing with its own collision."));
                return true;
            }
            return false;
        }
        if (*ReadyS < 0.0) {
            *ReadyS = Now;
        }
        if (Now - *ReadyS < WaitS) {
            return false;
        }
        Check(*PlayWorld());
        return true;
    }));
    ADD_LATENT_AUTOMATION_COMMAND(FEndPlayMapCommand());
    ADD_LATENT_AUTOMATION_COMMAND(FFunctionLatentCommand([]() { return PlayWorld() == nullptr; }));
}

// The scene's static meshes whose asset is named Name.
TArray<UStaticMeshComponent*> MeshesNamed(UWorld& World, const TCHAR* Name) {
    TArray<UStaticMeshComponent*> Found;
    for (TActorIterator<AActor> It(&World); It; ++It) {
        TInlineComponentArray<UStaticMeshComponent*> Meshes(*It);
        for (UStaticMeshComponent* Mesh : Meshes) {
            if (Mesh->GetStaticMesh() != nullptr && Mesh->GetStaticMesh()->GetName() == Name) {
                Found.Add(Mesh);
            }
        }
    }
    return Found;
}

// Whether a material is bark.
bool IsBark(const UMaterialInterface* Material) {
    if (Material == nullptr) {
        return false;
    }
    for (const TCHAR* Bark : kBarks) {
        if (Material->GetName().Contains(Bark)) {
            return true;
        }
    }
    return false;
}

// Where a trace from Start to End first meets Mesh's own triangles (its complex collision, which
// the trace meets though it ignores the Drone channel), and with what material there.
struct FTraced {
    FHitResult Hit;
    const UMaterialInterface* Material = nullptr;
};

std::optional<FTraced> Trace(const UStaticMeshComponent& Mesh, const FVector& Start,
                             const FVector& End) {
    FCollisionQueryParams Params(SCENE_QUERY_STAT(ArenaTest), /*bInTraceComplex=*/true);
    Params.bReturnFaceIndex = true;
    FTraced Traced;
    if (!const_cast<UStaticMeshComponent&>(Mesh).LineTraceComponent(Traced.Hit, Start, End,
                                                                    Params)) {
        return std::nullopt;
    }
    int32 Section = 0;
    Traced.Material = Mesh.GetMaterialFromCollisionFaceIndex(Traced.Hit.FaceIndex, Section);
    return Traced;
}

// Whether the level's wood has a triangle within RadiusCm of PointCm.
bool WoodNear(const FUnrealSurfaces& Level, const FVector& PointCm, double RadiusCm) {
    TArray<sim::Contact> Touching;
    Level.Trees().WoodOverlaps(PointCm, RadiusCm, Touching);
    return !Touching.IsEmpty();
}

// Whether the level's wood is where a trace met a tree's bark, to about 1 cm: looked for from
// half a centimetre out from the bark, as right on a triangle there's no way out of it to give.
bool WoodAt(const FUnrealSurfaces& Level, const FHitResult& Hit) {
    FVector Out = Hit.ImpactNormal;
    if (FVector::DotProduct(Out, Hit.TraceStart - Hit.ImpactPoint) < 0.0) {
        Out = -Out;
    }
    return WoodNear(Level, Hit.ImpactPoint + (0.5 * Out), 1.5);
}

// How far Point is out from a tree's trunk: from the upright axis of its mesh, scaled as the tree
// is placed.
double OutFromTrunkCm(const UStaticMeshComponent& Tree, const FVector& Point) {
    const FTransform& Where = Tree.GetComponentTransform();
    const FVector Local = Where.InverseTransformPosition(Point);
    return FVector2D(Local.X * Where.GetScale3D().X, Local.Y * Where.GetScale3D().Y).Size();
}

// Metres, North-East-Down, from Unreal's centimetres, and back.
fc::Vec3 FromUnreal(const FVector& Cm) {
    return {.x = static_cast<float>(Cm.X) / 100.0F,
            .y = static_cast<float>(Cm.Y) / 100.0F,
            .z = -static_cast<float>(Cm.Z) / 100.0F};
}

FVector ToUnreal(fc::Vec3 M) {
    return {100.0 * M.x, 100.0 * M.y, -100.0 * M.z};
}

// A way (a unit vector) in Unreal's frame as one North-East-Down, and back.
fc::Vec3 WayFromUnreal(const FVector& Way) {
    return {.x = static_cast<float>(Way.X),
            .y = static_cast<float>(Way.Y),
            .z = -static_cast<float>(Way.Z)};
}

FVector WayToUnreal(fc::Vec3 Way) {
    return {Way.x, Way.y, -Way.z};
}

// How far along the line from StartCm, along Along, it first comes within a centimetre or so of
// the level's wood, looked at every centimetre up to MaxCm: none if it doesn't.
std::optional<double> WoodAlong(const FUnrealSurfaces& Level, const FVector& StartCm,
                                const FVector& Along, double MaxCm) {
    for (double OnCm = 0.0; OnCm <= MaxCm; OnCm += 1.0) {
        if (WoodNear(Level, StartCm + (OnCm * Along), 1.5)) {
            return OnCm;
        }
    }
    return std::nullopt;
}

// The way out of the level's wood (Unreal's frame) where a line along Along first meets it at
// PointCm: from the nearest triangle to a point a centimetre back along the line.
FVector WoodWayOut(const FUnrealSurfaces& Level, const FVector& PointCm, const FVector& Along) {
    TArray<sim::Contact> Touching;
    Level.Trees().WoodOverlaps(PointCm - Along, 3.0, Touching);
    const sim::Contact* Deepest = nullptr;
    for (const sim::Contact& Contact : Touching) {
        Deepest = Deepest == nullptr || Contact.depth_m > Deepest->depth_m ? &Contact : Deepest;
    }
    return Deepest != nullptr ? WayToUnreal(Deepest->normal) : FVector::ZeroVector;
}

// The quad thrown from StartCm at SpeedMps along Along (a level unit vector, Unreal's frame),
// rising at first as much as it would fall in RiseS: where it ends after Seconds, and the farthest
// it got along the way, in metres, looked at every 10 ms.
struct FThrown {
    sim::QuadState End;
    float FarthestM = 0.0F;
};

FThrown ThrowAlong(const sim::Surfaces& Surfaces, const FVector& StartCm, const FVector& Along,
                   float SpeedMps, float RiseS, float Seconds) {
    const fc::Vec3 Start = FromUnreal(StartCm);
    const fc::Vec3 Way = WayFromUnreal(Along);
    fc::Vec3 Velocity = Way * SpeedMps;
    Velocity.z = -0.5F * 9.81F * RiseS;
    FThrown Thrown;
    const int32 Looks = FMath::RoundToInt32(Seconds / 0.01F);
    for (int32 Look = 1; Look <= Looks; ++Look) {
        Thrown.End = FDroneSimulation::Throw(Surfaces, Start, Velocity, 0.01F * Look, kWaterDepthM);
        Thrown.FarthestM =
            FMath::Max(Thrown.FarthestM, fc::dot(Thrown.End.position_m - Start, Way));
    }
    return Thrown;
}

// The quad dropped from StartCm: how it is when it first falls below BelowCm (to 10 ms), how long
// that took, if it does within MaxS, and the hardest hit on the way that would have crashed a real
// quad, if any. It only ever falls, with nothing in its way.
struct FFell {
    sim::QuadState Quad;
    float TookS = 0.0F;
    bool bFell = false;
    std::optional<sim::HardHit> HardestHit;
};

FFell DropTo(const sim::Surfaces& Surfaces, const FVector& StartCm, double BelowCm, float MaxS) {
    const auto After = [&](float Seconds, std::optional<sim::HardHit>* OutHardestHit = nullptr) {
        return FDroneSimulation::Throw(Surfaces, FromUnreal(StartCm), fc::Vec3{}, Seconds,
                                       kWaterDepthM, OutHardestHit);
    };
    const auto Below = [&](float Seconds) {
        return ToUnreal(After(Seconds).position_m).Z < BelowCm;
    };
    FFell Fell;
    if (!Below(MaxS)) {
        return Fell;
    }
    float Above = 0.0F;
    float Fallen = MaxS;
    while (Fallen - Above > 0.01F) {
        const float Half = 0.5F * (Above + Fallen);
        (Below(Half) ? Fallen : Above) = Half;
    }
    Fell.Quad = After(Fallen, &Fell.HardestHit);
    Fell.TookS = Fallen;
    Fell.bFell = true;
    return Fell;
}

} // namespace DroneSimArenaTest

using namespace DroneSimArenaTest;

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FArenaSitsOnStartTest, "DroneSim.Arena.SitsOnStart",
                                 EAutomationTestFlags::EditorContext |
                                     EAutomationTestFlags::EngineFilter)

bool FArenaSitsOnStartTest::RunTest(const FString& Parameters) {
    if (!HasPack(*this)) {
        return true;
    }
    PlayAndCheck(this, 1.0, [this](UWorld& /*World*/) {
        const sim::QuadState Quad = Simulation()->GetSimulation().Snapshot().quad;
        TestTrue(TEXT("The quad is on the ground"), Quad.on_ground);
        TestTrue(FString::Printf(TEXT("The quad is on the scene's start, the level's origin, not "
                                      "down at the water: (%.3f, %.3f, %.3f) m"),
                                 Quad.position_m.x, Quad.position_m.y, Quad.position_m.z),
                 FMath::Abs(Quad.position_m.x) < kNearM && FMath::Abs(Quad.position_m.y) < kNearM &&
                     FMath::Abs(Quad.position_m.z) < kNearM);
        const sim::Bounds Edges = Simulation()->GetSimulation().MapBounds();
        TestNearlyEqual(TEXT("The south edge"), Edges.north_min_m, -1150.0F, 0.01F);
        TestNearlyEqual(TEXT("The north edge"), Edges.north_max_m, 1150.0F, 0.01F);
        TestNearlyEqual(TEXT("The west edge"), Edges.east_min_m, -1150.0F, 0.01F);
        TestNearlyEqual(TEXT("The east edge"), Edges.east_max_m, 1150.0F, 0.01F);
        // The map is all the water there is, and no more: its corners are inside the sky floor's
        // rim, where the water ends.
        for (const float NorthM : {Edges.north_min_m, Edges.north_max_m}) {
            for (const float EastM : {Edges.east_min_m, Edges.east_max_m}) {
                const FVector CornerCm(100.0 * NorthM, 100.0 * EastM, 0.0);
                TestTrue(FString::Printf(TEXT("The corner %.0f m north, %.0f m east is over water"),
                                         NorthM, EastM),
                         FVector::Dist2D(CornerCm, kSkyFloorMiddleCm) < kSkyFloorRimCm);
            }
        }
    });
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FArenaWoodAndLeavesTest, "DroneSim.Arena.WoodAndLeaves",
                                 EAutomationTestFlags::EditorContext |
                                     EAutomationTestFlags::EngineFilter)

bool FArenaWoodAndLeavesTest::RunTest(const FString& Parameters) {
    if (!HasPack(*this)) {
        return true;
    }
    // A second in, so what was set to ignore the Drone channel as play began is so in Unreal's
    // collision too.
    PlayAndCheck(this, 1.0, [this](UWorld& World) {
        const FDroneSimulation& Sim = Simulation()->GetSimulation();
        if (!TestTrue(TEXT("The Arena plays with its own collision"),
                      Sim.MapSurfaces() != nullptr)) {
            return;
        }
        // What the game's quad hits (ADroneMapCollision's), and the level with nothing sorted: no
        // wood, no foliage, the plants and trees already ignoring the Drone channel.
        const auto& Level = static_cast<const FUnrealSurfaces&>(*Sim.MapSurfaces());
        const FUnrealSurfaces Bare(World);
        const FLevelTrees::FSorted& Sorted = Level.Trees().Sorted();
        AddInfo(FString::Printf(TEXT("Sorted as play began in %.0f ms: %d trees, their wood %d "
                                     "triangles to hit (%d more left to their leaves as twigs), "
                                     "leaves of %d meshes in %d places, %d of them plants, all in "
                                     "%.1f MB"),
                                1000.0 * Sorted.Seconds, Sorted.Trees, Sorted.WoodTriangles,
                                Sorted.Twigs, Sorted.LeafMeshes, Sorted.LeafPlacements,
                                Sorted.Plants, static_cast<double>(Sorted.Bytes) / 1048576.0));

        // Every plant and every tree ignores the Drone channel, and every tree named here was
        // sorted as one. A level may have other trees from the same folders.
        int32 Plants = 0;
        int32 SolidPlants = 0;
        for (TActorIterator<AActor> It(&World); It; ++It) {
            TInlineComponentArray<UStaticMeshComponent*> Meshes(*It);
            for (UStaticMeshComponent* Mesh : Meshes) {
                if (Mesh->GetStaticMesh() != nullptr &&
                    Mesh->GetStaticMesh()->GetPathName().Contains(kFoliage)) {
                    ++Plants;
                    SolidPlants += Mesh->GetCollisionResponseToChannel(ECC_Drone) != ECR_Ignore;
                }
            }
        }
        TestTrue(FString::Printf(TEXT("The scene has its ferns, grass, flowers and bushes (%d)"),
                                 Plants),
                 Plants > 100);
        TestEqual(TEXT("All of them ignore the Drone channel"), SolidPlants, 0);
        int32 Trees = 0;
        for (const TCHAR* Kind : kTrees) {
            const TArray<UStaticMeshComponent*> Placed = MeshesNamed(World, Kind);
            TestTrue(FString::Printf(TEXT("The scene has its %s"), Kind), !Placed.IsEmpty());
            int32 Ignoring = 0;
            for (const UStaticMeshComponent* Tree : Placed) {
                Ignoring += Tree->GetCollisionResponseToChannel(ECC_Drone) == ECR_Ignore;
            }
            TestEqual(
                FString::Printf(TEXT("All %d %s ignore the Drone channel"), Placed.Num(), Kind),
                Ignoring, Placed.Num());
            Trees += Placed.Num();
        }
        TestTrue(FString::Printf(TEXT("Every named tree is sorted as one: %d named, %d sorted"),
                                 Trees, Sorted.Trees),
                 Sorted.Trees >= Trees);

        // The trees' leaves, the bushes, ferns, flowers and heather are foliage; the grass and the
        // dead leaves aren't, nor are the stumps and logs, which have no leaves. And the heather is
        // soft where it grows: foliage 30 cm up from the middle of a clump.
        const auto Foliage = [&](const TCHAR* Name, bool bShould) {
            const TArray<UStaticMeshComponent*> Placed = MeshesNamed(World, Name);
            if (TestTrue(FString::Printf(TEXT("The scene has its %s"), Name), !Placed.IsEmpty())) {
                TestEqual(FString::Printf(TEXT("%s is foliage"), Name),
                          Level.Trees().HasFoliageOf(*Placed[0]->GetStaticMesh()), bShould);
            }
        };
        for (const TCHAR* Name : kFoliagePlants) {
            Foliage(Name, true);
        }
        for (const TCHAR* Name : kFlownThrough) {
            Foliage(Name, false);
        }
        Foliage(kHillTree, true);
        Foliage(kPine, true);
        Foliage(kFlowerTree, true);
        Foliage(kStump, false);
        Foliage(kLog, false);
        int32 Clumps = 0;
        int32 SoftClumps = 0;
        for (const UStaticMeshComponent* Heather : MeshesNamed(World, kFoliagePlants[0])) {
            const auto* Instanced = Cast<UInstancedStaticMeshComponent>(Heather);
            for (int32 Index = 0;
                 Index < (Instanced != nullptr ? Instanced->GetInstanceCount() : 1); ++Index) {
                FTransform Where = Heather->GetComponentTransform();
                if (Instanced != nullptr) {
                    Instanced->GetInstanceTransform(Index, Where, /*bWorldSpace=*/true);
                }
                ++Clumps;
                SoftClumps +=
                    Level.foliage(FromUnreal(Where.TransformPosition(FVector(13.0, -6.0, 30.0))),
                                  sim::kQuadRadiusM) > 0.2F;
            }
        }
        TestTrue(FString::Printf(TEXT("The heather is soft where it grows: %d of %d clumps"),
                                 SoftClumps, Clumps),
                 Clumps > 100 && SoftClumps == Clumps);

        // The wood is where Unreal's own traces find bark: traced level from 10 m out at a tree's
        // trunk, low down, from eight ways, wherever the trace first meets bark the level's wood is
        // within 1 cm. Not the fallen logs: they have only capsules for Unreal to trace, none of
        // their own triangles (the throws at them, below, aim at their middles instead).
        int32 Barks = 0;
        int32 Missing = 0;
        FString MissingAt;
        for (const TCHAR* Kind : kTrees) {
            int32 Tries = 0;
            int32 Met = 0;
            int32 OnTriangles = 0;
            int32 Traced = 0;
            for (const UStaticMeshComponent* Tree : MeshesNamed(World, Kind)) {
                const FBox Box = Tree->Bounds.GetBox();
                const FVector Foot = Tree->GetComponentLocation();
                const FVector Aim(Foot.X, Foot.Y, FMath::Lerp(Box.Min.Z, Box.Max.Z, 0.15));
                for (int32 Way = 0; Way < 8; ++Way) {
                    const double Angle = Way * UE_PI / 4.0;
                    const FVector Along(FMath::Cos(Angle), FMath::Sin(Angle), 0.0);
                    const std::optional<FTraced> Hit =
                        Trace(*Tree, Aim - (1000.0 * Along), Aim + (200.0 * Along));
                    ++Tries;
                    Met += Hit.has_value();
                    OnTriangles += Hit && Hit->Hit.FaceIndex >= 0;
                    if (!Hit || !IsBark(Hit->Material)) {
                        continue;
                    }
                    ++Traced;
                    if (!WoodAt(Level, Hit->Hit)) {
                        ++Missing;
                        MissingAt =
                            FString::Printf(TEXT("%s's %s at %s"), Kind, *Hit->Material->GetName(),
                                            *Hit->Hit.ImpactPoint.ToString());
                    }
                }
            }
            if (Kind == kLog) {
                TestEqual(FString::Printf(TEXT("Unreal's traces meet the scene's %s on capsules, "
                                               "not on its triangles (%d of %d met it)"),
                                          Kind, Met, Tries),
                          OnTriangles, 0);
                continue;
            }
            TestTrue(FString::Printf(TEXT("Traces meet the bark of the scene's %s (%d of %d met "
                                          "it, %d on its own triangles, %d on bark)"),
                                     Kind, Met, Tries, OnTriangles, Traced),
                     Traced > 0);
            Barks += Traced;
        }
        TestEqual(FString::Printf(TEXT("The level's wood is where they meet it, to 1 cm, at all "
                                       "%d (missing at %s)"),
                                  Barks, *MissingAt),
                  Missing, 0);
        AddInfo(FString::Printf(TEXT("Unreal's traces met the trees' bark %d times; the level's "
                                     "wood was there, to 1 cm, at %d of them"),
                                Barks, Barks - Missing));

        // Thrown at wood, level, from 40 cm short of touching it, at 3 m/s, rising at first as much
        // as it falls on the way, for 0.3 s: the quad is stopped or bounces off, never getting more
        // than 15 cm past touching it (a little, as it slides down wood that slants, falling),
        // where past the middle of the thinnest wood that's solid would be 17 cm; and it ends no
        // more than half a metre back from the farthest it got. Without the wood, with nothing
        // else in the way, it would fly on, 85 cm or more. It touches the first wood along its
        // line, which must face it, near enough. Thrown at a tall pine's trunk, 1 to 2 m up, and a
        // pine's branch, 1.5 m or more out from its trunk, where Unreal's traces meet bark; and at
        // a fallen log's middle.
        constexpr float kShortM = 0.4F;
        constexpr float kThrowS = 0.3F;
        struct FTries {
            int32 Aims = 0;     // lines tried
            int32 NoWood = 0;   // no wood met along them
            int32 Slanting = 0; // the wood's face slanting too much
            int32 Blocked = 0;  // something else in the way
            FString Said() const {
                return FString::Printf(TEXT("%d tried: no wood on %d, %d slanting, %d blocked"),
                                       Aims, NoWood, Slanting, Blocked);
            }
        };
        // Along Along, at the first wood from FromCm on, up to MaxCm on.
        const auto ThrowAt = [&](const TCHAR* What, const FVector& FromCm, const FVector& Along,
                                 double MaxCm, FTries& Tries) {
            ++Tries.Aims;
            const std::optional<double> OnCm = WoodAlong(Level, FromCm, Along, MaxCm);
            if (!OnCm) {
                ++Tries.NoWood;
                return false;
            }
            const FVector TouchCm = FromCm + (*OnCm * Along);
            if (FVector::DotProduct(WoodWayOut(Level, TouchCm, Along), -Along) < 0.95) {
                ++Tries.Slanting;
                return false;
            }
            const FVector Start = TouchCm - (100.0 * (sim::kQuadRadiusM + kShortM) * Along);
            const float RiseS = kShortM / 3.0F;
            const FThrown Free = ThrowAlong(Bare, Start, Along, 3.0F, RiseS, kThrowS);
            if (Free.FarthestM < 0.85F) {
                ++Tries.Blocked;
                return false;
            }
            const FThrown Hitting = ThrowAlong(Level, Start, Along, 3.0F, RiseS, kThrowS);
            const float EndedM =
                fc::dot(Hitting.End.position_m - FromUnreal(Start), WayFromUnreal(Along));
            TestTrue(FString::Printf(TEXT("Thrown at %s, at %s, the quad never gets through: "
                                          "%.3f m on from its start at the farthest, touching at "
                                          "%.1f m (%.2f m on without the wood)"),
                                     What, *TouchCm.ToString(), Hitting.FarthestM, kShortM,
                                     Free.FarthestM),
                     Hitting.FarthestM < kShortM + 0.15F);
            TestTrue(FString::Printf(TEXT("It ends no more than 0.5 m back from the farthest it "
                                          "got: %.3f m"),
                                     Hitting.FarthestM - EndedM),
                     Hitting.FarthestM - EndedM < 0.5F);
            AddInfo(FString::Printf(TEXT("Thrown at %s: %.3f m on at the farthest, touching at "
                                         "%.1f m; it ends %.3f m on (%.2f m on without the wood)"),
                                    What, Hitting.FarthestM, kShortM, EndedM, Free.FarthestM));
            return true;
        };
        // Where Unreal's traces meet bark, at heights FromUp to ToUp of the tree, LeastOutCm or
        // more out from its trunk.
        const auto ThrowAtBark = [&](const TCHAR* What, const TCHAR* Kind, double FromUp,
                                     double ToUp, double LeastOutCm) {
            FTries Tries;
            for (const UStaticMeshComponent* Tree : MeshesNamed(World, Kind)) {
                const FBox Box = Tree->Bounds.GetBox();
                const FVector Foot = Tree->GetComponentLocation();
                for (int32 Height = 0; Height < 8; ++Height) {
                    const double Up = FMath::Lerp(FromUp, ToUp, Height / 7.0);
                    const FVector Aim(Foot.X, Foot.Y, FMath::Lerp(Box.Min.Z, Box.Max.Z, Up));
                    for (int32 Way = 0; Way < 16; ++Way) {
                        const double Angle = Way * UE_PI / 8.0;
                        const FVector Along(FMath::Cos(Angle), FMath::Sin(Angle), 0.0);
                        const std::optional<FTraced> Hit =
                            Trace(*Tree, Aim - (1000.0 * Along), Aim + (200.0 * Along));
                        if (Hit && IsBark(Hit->Material) &&
                            OutFromTrunkCm(*Tree, Hit->Hit.ImpactPoint) >= LeastOutCm &&
                            ThrowAt(What, Hit->Hit.ImpactPoint - (30.0 * Along), Along, 32.0,
                                    Tries)) {
                            return;
                        }
                    }
                }
            }
            AddError(FString::Printf(TEXT("The quad can't be thrown at %s with nothing else in "
                                          "the way: %s"),
                                     What, *Tries.Said()));
        };
        ThrowAtBark(TEXT("a pine's trunk"), kTallPine, 0.05, 0.1, 0.0);
        ThrowAtBark(TEXT("a pine's branch"), kPine, 0.35, 0.75, 150.0);
        // At a log's middle, from 2 m out, across it.
        [&] {
            FTries Tries;
            for (const UStaticMeshComponent* Log : MeshesNamed(World, kLog)) {
                const FTransform& Where = Log->GetComponentTransform();
                const FVector Lying = Where.TransformVectorNoScale(FVector::ForwardVector);
                for (const FVector& Middle : kLogMiddle) {
                    const FVector Aim = Where.TransformPosition(Middle);
                    for (int32 Way = 0; Way < 16; ++Way) {
                        const double Angle = Way * UE_PI / 8.0;
                        const FVector Along(FMath::Cos(Angle), FMath::Sin(Angle), 0.0);
                        if (FMath::Abs(FVector::DotProduct(Along, Lying)) < 0.5 &&
                            ThrowAt(TEXT("a log"), Aim - (200.0 * Along), Along, 200.0, Tries)) {
                            return;
                        }
                    }
                }
            }
            AddError(FString::Printf(TEXT("The quad can't be thrown at a log with nothing else in "
                                          "the way: %s"),
                                     *Tries.Said()));
        }();

        // Dropped through a hill tree's crown: of the lines straight down through the crowns of
        // the five biggest hill trees, 50 cm apart, the one through the most leaves where nothing
        // of the wood, nor anything else, comes within 15 cm of the quad's ball, from 1 m above the
        // leaves to 2 m below them. Dropped down it, the quad falls out underneath the leaves,
        // having hit nothing hard, slower than it falls there without them.
        struct FDropLine {
            FVector TopCm;          // 1 m above the leaves
            double LeavesEndCm = 0; // the bottom of the leaves
            float Leaves = 0.0F;    // the foliage along it, summed every 10 cm
        };
        TArray<FDropLine> Lines;
        TArray<UStaticMeshComponent*> HillTrees = MeshesNamed(World, kHillTree);
        HillTrees.Sort([](const UStaticMeshComponent& A, const UStaticMeshComponent& B) {
            return A.Bounds.GetBox().GetVolume() > B.Bounds.GetBox().GetVolume();
        });
        for (int32 TreeIndex = 0; TreeIndex < FMath::Min(HillTrees.Num(), 5); ++TreeIndex) {
            const FBox Box = HillTrees[TreeIndex]->Bounds.GetBox();
            for (double X = Box.Min.X + 25.0; X < Box.Max.X; X += 50.0) {
                for (double Y = Box.Min.Y + 25.0; Y < Box.Max.Y; Y += 50.0) {
                    FDropLine Line;
                    double LeavesTopCm = 0.0;
                    for (double Z = Box.Max.Z + 50.0; Z > Box.Min.Z; Z -= 10.0) {
                        const float Thick =
                            Level.foliage(FromUnreal(FVector(X, Y, Z)), sim::kQuadRadiusM);
                        if (Thick > 0.0F) {
                            LeavesTopCm = Line.Leaves > 0.0F ? LeavesTopCm : Z;
                            Line.LeavesEndCm = Z;
                            Line.Leaves += Thick;
                        }
                    }
                    if (Line.Leaves > 0.0F) {
                        Line.TopCm = FVector(X, Y, LeavesTopCm + 100.0);
                        Lines.Add(Line);
                    }
                }
            }
        }
        Lines.Sort([](const FDropLine& A, const FDropLine& B) { return A.Leaves > B.Leaves; });
        const float ClearM = sim::kQuadRadiusM + 0.15F;
        const FDropLine* Drop = nullptr;
        TArray<sim::Contact> Touching;
        for (const FDropLine& Line : Lines) {
            bool bClear = true;
            for (double Z = Line.TopCm.Z; bClear && Z > Line.LeavesEndCm - 200.0; Z -= 10.0) {
                const FVector Point(Line.TopCm.X, Line.TopCm.Y, Z);
                Bare.Overlaps(FromUnreal(Point), ClearM, Touching);
                bClear = Touching.IsEmpty() && !WoodNear(Level, Point, 100.0 * ClearM);
            }
            if (bClear) {
                Drop = &Line;
                break;
            }
        }
        if (!TestTrue(TEXT("There's a way down through a hill tree's crown clear of its wood"),
                      Drop != nullptr)) {
            return;
        }
        const float LeavesM =
            static_cast<float>(Drop->TopCm.Z - 100.0 - Drop->LeavesEndCm) / 100.0F;
        AddInfo(FString::Printf(TEXT("Dropped through %.1f m of a crown's leaves, %.2f thick on "
                                     "average, at %s"),
                                LeavesM, Drop->Leaves / (10.0F * LeavesM + 1.0F),
                                *Drop->TopCm.ToString()));
        const double OutCm = Drop->LeavesEndCm - 50.0;
        const FFell Through = DropTo(Level, Drop->TopCm, OutCm, 6.0F);
        const FFell Open = DropTo(Bare, Drop->TopCm, OutCm, 6.0F);
        AddInfo(FString::Printf(TEXT("It falls out underneath in %.2f s, at %.1f m/s (%.2f s and "
                                     "%.1f m/s without the leaves)"),
                                Through.TookS, fc::length(Through.Quad.velocity_mps), Open.TookS,
                                fc::length(Open.Quad.velocity_mps)));
        if (TestTrue(FString::Printf(TEXT("Dropped down it, the quad falls out underneath the "
                                          "leaves within 6 s: in %.2f s, %.2f s without them"),
                                     Through.TookS, Open.TookS),
                     Through.bFell && Open.bFell)) {
            TestFalse(TEXT("Nothing in the leaves hits it hard"), Through.HardestHit.has_value());
            TestTrue(FString::Printf(TEXT("The leaves slow it: %.1f m/s as it comes out, %.1f m/s "
                                          "there without them"),
                                     fc::length(Through.Quad.velocity_mps),
                                     fc::length(Open.Quad.velocity_mps)),
                     fc::length(Through.Quad.velocity_mps) <
                         fc::length(Open.Quad.velocity_mps) - 1.0F);
        }
    });
    return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS && WITH_EDITOR
