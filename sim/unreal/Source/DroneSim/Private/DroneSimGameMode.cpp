#include "DroneSimGameMode.h"

#include "DroneQuad.h"
#include "DroneSimHud.h"
#include "DroneSimPlayerController.h"

ADroneSimGameMode::ADroneSimGameMode() {
    DefaultPawnClass = ADroneQuad::StaticClass();
    PlayerControllerClass = ADroneSimPlayerController::StaticClass();
    HUDClass = ADroneSimHud::StaticClass();
}
