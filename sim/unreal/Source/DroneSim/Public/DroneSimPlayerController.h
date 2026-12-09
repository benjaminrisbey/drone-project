#pragma once

// The keyboard, through Enhanced Input: R starts again (the quad back on the pad, disarmed) and C
// changes the camera. The actions and their keys are made here in code.

#include "CoreMinimal.h"
#include "GameFramework/PlayerController.h"

#include "DroneSimPlayerController.generated.h"

class UDroneSimSubsystem;
class UInputAction;
class UInputMappingContext;

UCLASS()
class DRONESIM_API ADroneSimPlayerController : public APlayerController {
    GENERATED_BODY()

public:
    // Shows the mouse cursor over the game: the quad flies from the radio, and the mouse stays
    // the desktop's (Config/DefaultInput.ini: never kept or locked in the game's window).
    ADroneSimPlayerController();

protected:
    void SetupInputComponent() override;
    void BeginPlay() override;

private:
    void OnResetKey();
    void OnCameraKey();

    UDroneSimSubsystem* Simulation() const;
    void UseKeys();

    UPROPERTY(Transient)
    TObjectPtr<UInputMappingContext> Keys;
    UPROPERTY(Transient)
    TArray<TObjectPtr<UInputAction>> KeyActions;
};
