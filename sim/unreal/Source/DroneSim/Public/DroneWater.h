#pragma once

// The water a level lays round a pack's own (the Arena's): strips of the pack's water floor,
// added to this actor when the level was made, out to the level's horizon. As play
// begins it turns off the planar reflections the level's streamed-in levels have. Paragon's
// mirrors only its own square of water, which leaves that square duller than the water round it,
// and it draws the whole scene a second time each frame to do it.

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"

#include "DroneWater.generated.h"

UCLASS()
class DRONESIM_API ADroneWater : public AActor {
    GENERATED_BODY()

public:
    ADroneWater();

protected:
    void BeginPlay() override;
};
