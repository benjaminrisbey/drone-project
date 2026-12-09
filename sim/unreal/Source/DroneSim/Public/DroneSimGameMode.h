#pragma once

// The simulator's game: the quad as the player's pawn, the keys, and the overlay. It's every
// level's game mode (GlobalDefaultGameMode in Config/DefaultEngine.ini).

#include "CoreMinimal.h"
#include "GameFramework/GameModeBase.h"

#include "DroneSimGameMode.generated.h"

UCLASS()
class DRONESIM_API ADroneSimGameMode : public AGameModeBase {
    GENERATED_BODY()

public:
    ADroneSimGameMode();
};
