#pragma once

// What the quad can hit in a level, handed to the simulation when play begins: the level's own
// collision on the Drone channel (FUnrealSurfaces), the level's edges, and the flat ground.

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "Templates/UniquePtr.h"
#include "UnrealSurfaces.h"

#include "DroneMapCollision.generated.h"

UCLASS()
class DRONESIM_API ADroneMapCollision : public AActor {
    GENERATED_BODY()

public:
    ADroneMapCollision();

    // The level's edges, in metres from the pad (X the south edge, Y the north edge), past which
    // the quad is out of the map.
    UPROPERTY(EditAnywhere, Category = "Map")
    FVector2D NorthEdgesM = FVector2D(-50.0, 50.0);

    // The same for the west (X) and east (Y) edges.
    UPROPERTY(EditAnywhere, Category = "Map")
    FVector2D EastEdgesM = FVector2D(-50.0, 50.0);

    // How far below the pad the flat ground lies. The level's own floors hold the quad up; the
    // flat ground only catches it below them, so it goes below the lowest.
    UPROPERTY(EditAnywhere, Category = "Map")
    float FlatGroundDepthM = 10.0F;

    // The plants and trees, each by a piece of its asset's path, as FLevelTrees::SortMeshes
    // sorts them as play begins: for a pack's own levels, whose pieces can't be set up where
    // they're placed. First, meshes the quad flies through as if they weren't there: grass, dead
    // leaves ("/Grass/").
    UPROPERTY(EditAnywhere, Category = "Map")
    TArray<FString> FlyThroughMeshes;

    // Trees ("/Trees/"): their wood is solid, trunks, branches and fallen logs, and their leaves
    // are foliage, which the quad pushes through, slowed and shaken.
    UPROPERTY(EditAnywhere, Category = "Map")
    TArray<FString> TreeMeshes;

    // Plants that are foliage, every triangle of them: bushes, ferns, flowers ("/Foliage/").
    UPROPERTY(EditAnywhere, Category = "Map")
    TArray<FString> PlantMeshes;

    // A tree's materials that are leaves, not wood, by a piece of their name or their slot's.
    // Those drawn masked, see-through or two-sided are leaves whatever their name.
    UPROPERTY(EditAnywhere, Category = "Map")
    TArray<FString> LeafMaterials{TEXT("Leaf"), TEXT("Leaves"), TEXT("Frond"), TEXT("Petal"),
                                  TEXT("Billboard")};

protected:
    void BeginPlay() override;
    void EndPlay(const EEndPlayReason::Type EndPlayReason) override;

private:
    // The level's collision, while the simulation uses it.
    TUniquePtr<FUnrealSurfaces> LevelSurfaces;
};
