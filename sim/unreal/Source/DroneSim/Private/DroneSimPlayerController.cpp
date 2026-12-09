#include "DroneSimPlayerController.h"

#include "DroneQuad.h"
#include "DroneSimSubsystem.h"
#include "Engine/LocalPlayer.h"
#include "Engine/World.h"
#include "EnhancedInputComponent.h"
#include "EnhancedInputSubsystems.h"
#include "InputAction.h"
#include "InputCoreTypes.h"
#include "InputMappingContext.h"

ADroneSimPlayerController::ADroneSimPlayerController() {
    bShowMouseCursor = true;
}

void ADroneSimPlayerController::SetupInputComponent() {
    Super::SetupInputComponent();

    struct FKeyBinding {
        FKey Key;
        const TCHAR* Name;
        void (ADroneSimPlayerController::*Handler)();
    };
    const FKeyBinding Bindings[] = {
        {EKeys::R, TEXT("Reset"), &ADroneSimPlayerController::OnResetKey},
        {EKeys::C, TEXT("Camera"), &ADroneSimPlayerController::OnCameraKey},
    };

    UEnhancedInputComponent* Input = Cast<UEnhancedInputComponent>(InputComponent);
    if (Input == nullptr) {
        return; // Config/DefaultInput.ini makes every input component an Enhanced Input one
    }
    if (Keys == nullptr) {
        Keys = NewObject<UInputMappingContext>(this, TEXT("SimulatorKeys"));
        for (const FKeyBinding& Binding : Bindings) {
            UInputAction* Action = NewObject<UInputAction>(this, Binding.Name);
            Action->ValueType = EInputActionValueType::Boolean;
            Keys->MapKey(Action, Binding.Key);
            KeyActions.Add(Action);
        }
    }
    for (int32 I = 0; I < KeyActions.Num(); ++I) {
        // Started: once as the key goes down, not every frame it's held.
        Input->BindAction(KeyActions[I], ETriggerEvent::Started, this, Bindings[I].Handler);
    }
    UseKeys();
}

void ADroneSimPlayerController::BeginPlay() {
    Super::BeginPlay();
    UseKeys();
}

void ADroneSimPlayerController::UseKeys() {
    const ULocalPlayer* Player = GetLocalPlayer();
    if (Keys == nullptr || Player == nullptr) {
        return;
    }
    if (UEnhancedInputLocalPlayerSubsystem* Input =
            ULocalPlayer::GetSubsystem<UEnhancedInputLocalPlayerSubsystem>(Player)) {
        Input->AddMappingContext(Keys, 0);
    }
}

UDroneSimSubsystem* ADroneSimPlayerController::Simulation() const {
    const UWorld* World = GetWorld();
    return World != nullptr ? World->GetSubsystem<UDroneSimSubsystem>() : nullptr;
}

void ADroneSimPlayerController::OnResetKey() {
    if (UDroneSimSubsystem* Sim = Simulation()) {
        Sim->Reset();
    }
}

void ADroneSimPlayerController::OnCameraKey() {
    if (ADroneQuad* Quad = Cast<ADroneQuad>(GetPawn())) {
        Quad->NextView();
    }
}
