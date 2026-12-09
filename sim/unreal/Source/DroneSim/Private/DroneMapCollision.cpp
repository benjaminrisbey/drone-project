#include "DroneMapCollision.h"

#include "Components/SceneComponent.h"
#include "DroneSim.h"
#include "DroneSimSubsystem.h"
#include "Engine/World.h"

ADroneMapCollision::ADroneMapCollision() {
    RootComponent = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
}

void ADroneMapCollision::BeginPlay() {
    Super::BeginPlay();
    UDroneSimSubsystem* Sim = GetWorld()->GetSubsystem<UDroneSimSubsystem>();
    if (Sim == nullptr) {
        return;
    }
    LevelSurfaces = MakeUnique<FUnrealSurfaces>(*GetWorld());
    const FLevelTrees::FSorted Sorted =
        LevelSurfaces->Trees().SortMeshes(*GetWorld(), {.FlyThrough = FlyThroughMeshes,
                                                        .Trees = TreeMeshes,
                                                        .Plants = PlantMeshes,
                                                        .LeafMaterials = LeafMaterials});
    if (!FlyThroughMeshes.IsEmpty() || !TreeMeshes.IsEmpty() || !PlantMeshes.IsEmpty()) {
        UE_LOG(LogDroneSim, Log,
               TEXT("Map: %d meshes flown through; %d trees, their wood %d triangles to hit (%d "
                    "more left to their leaves as twigs); leaves of %d meshes in %d places, %d of "
                    "them plants; sorted in %.0f ms, into %.1f MB."),
               Sorted.FlownThrough, Sorted.Trees, Sorted.WoodTriangles, Sorted.Twigs,
               Sorted.LeafMeshes, Sorted.LeafPlacements, Sorted.Plants, 1000.0 * Sorted.Seconds,
               static_cast<double>(Sorted.Bytes) / (1024.0 * 1024.0));
    }
    const sim::Bounds Edges{.north_min_m = static_cast<float>(NorthEdgesM.X),
                            .north_max_m = static_cast<float>(NorthEdgesM.Y),
                            .east_min_m = static_cast<float>(EastEdgesM.X),
                            .east_max_m = static_cast<float>(EastEdgesM.Y)};
    // Down is + in the simulation's world frame.
    Sim->SetLevelCollision(*LevelSurfaces, Edges, FlatGroundDepthM);
    UE_LOG(LogDroneSim, Log,
           TEXT("Map: the level's own collision, edges %.0f to %.0f m north and %.0f to %.0f m "
                "east, the flat ground %.1f m down."),
           Edges.north_min_m, Edges.north_max_m, Edges.east_min_m, Edges.east_max_m,
           FlatGroundDepthM);
}

void ADroneMapCollision::EndPlay(const EEndPlayReason::Type EndPlayReason) {
    if (UDroneSimSubsystem* Sim = GetWorld()->GetSubsystem<UDroneSimSubsystem>()) {
        Sim->ClearMap();
    }
    LevelSurfaces.Reset();
    Super::EndPlay(EndPlayReason);
}
