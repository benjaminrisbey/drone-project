// The simulator's game module: UDroneSimSubsystem runs our simulation every frame, ADroneQuad
// draws it, ADroneSimPlayerController takes the keys, ADroneSimHud shows the overlay, and
// ADroneSimGameMode puts them together.

#include "DroneSim.h"

#include "Modules/ModuleManager.h"

DEFINE_LOG_CATEGORY(LogDroneSim);

IMPLEMENT_PRIMARY_GAME_MODULE(FDefaultGameModuleImpl, DroneSim, "DroneSim");
