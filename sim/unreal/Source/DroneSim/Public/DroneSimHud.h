#pragma once

// The overlay: only what the pilot needs. Down the left: a radio that isn't there, armed or not
// and what stops it arming, a radio link that's gone, the mode. Along the bottom: the keys. Across
// the middle, for a moment: that the quad left the map.

#include "CoreMinimal.h"
#include "GameFramework/HUD.h"

#include "DroneSimHud.generated.h"

UCLASS()
class DRONESIM_API ADroneSimHud : public AHUD {
    GENERATED_BODY()

public:
    void DrawHUD() override;

    // The lines DrawHUD shows down the left-hand side: what the tests read.
    TArray<FString> StatusLines() const;
};
