#include "DroneWater.h"

#include "Components/SceneComponent.h"
#include "DroneSim.h"
#include "Engine/PlanarReflection.h"
#include "Engine/World.h"
#include "EngineUtils.h"

ADroneWater::ADroneWater() {
    RootComponent = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
    // The strips never move, and a static one can only hang from a static parent.
    RootComponent->SetMobility(EComponentMobility::Static);
}

void ADroneWater::BeginPlay() {
    Super::BeginPlay();
    int32 TurnedOff = 0;
    for (TActorIterator<APlanarReflection> It(GetWorld()); It; ++It) {
        // A hidden planar reflection leaves the scene: nothing mirrored, nothing drawn twice.
        It->SetActorHiddenInGame(true);
        ++TurnedOff;
    }
    if (TurnedOff > 0) {
        UE_LOG(LogDroneSim, Log,
               TEXT("Water: %d planar reflection(s) off, so all the water looks the same."),
               TurnedOff);
    }
}
