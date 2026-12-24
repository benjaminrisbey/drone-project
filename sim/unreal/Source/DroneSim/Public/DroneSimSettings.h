#pragma once

// The simulator's settings, in Project Settings under Game: the cameras (Config/DefaultGame.ini)
// and the radios (Config/DefaultRadio.ini).

#include "CoreMinimal.h"
#include "Engine/DeveloperSettings.h"

#include "DroneSimSettings.generated.h"

UCLASS(Config = Game, DefaultConfig, meta = (DisplayName = "Drone Simulator"))
class DRONESIM_API UDroneSimSettings : public UDeveloperSettings {
    GENERATED_BODY()

public:
    // How far the FPV camera looks up from the quad's level, as a real quad's camera is tilted up
    // to see ahead when it leans forward to fly: more for flying faster. 25 degrees is a calm
    // freestyle setting. Changes show at once, even in flight.
    UPROPERTY(Config, EditAnywhere, Category = "Cameras",
              meta = (ClampMin = "0", ClampMax = "60", Units = "Degrees"))
    float FpvCameraTiltDeg = 25.0F;
};

// Which of one radio's joystick axes is which stick or switch, over one way of connecting it.
USTRUCT()
struct DRONESIM_API FRadioAxisLayout {
    GENERATED_BODY()

    // What the game's log calls it, where it says which layout a radio is read with.
    UPROPERTY(EditAnywhere, Category = "Radio")
    FString Name;

    // The joystick's vendor and product IDs, in hex as lsusb and /proc/bus/input/devices show them.
    UPROPERTY(EditAnywhere, Category = "Radio")
    FString VendorId;
    UPROPERTY(EditAnywhere, Category = "Radio")
    FString ProductId;

    // Each stick's and switch's axis, counting from 0 in the order the joystick reports them.
    UPROPERTY(EditAnywhere, Category = "Radio", meta = (ClampMin = "0"))
    int32 Roll = 0;
    UPROPERTY(EditAnywhere, Category = "Radio", meta = (ClampMin = "0"))
    int32 Pitch = 1;
    UPROPERTY(EditAnywhere, Category = "Radio", meta = (ClampMin = "0"))
    int32 Throttle = 2;
    UPROPERTY(EditAnywhere, Category = "Radio", meta = (ClampMin = "0"))
    int32 Yaw = 3;
    UPROPERTY(EditAnywhere, Category = "Radio", meta = (ClampMin = "0"))
    int32 Arm = 4;
    UPROPERTY(EditAnywhere, Category = "Radio", meta = (ClampMin = "0"))
    int32 Mode = 5;

    // True for a joystick with these IDs.
    bool Matches(uint16 Vendor, uint16 Product) const;
};

// The radios the simulator knows, from Config/DefaultRadio.ini.
UCLASS(Config = Radio, DefaultConfig, meta = (DisplayName = "Radio"))
class DRONESIM_API URadioSettings : public UDeveloperSettings {
    GENERATED_BODY()

public:
    // Each radio over each way it connects. A joystick that isn't here (and isn't a gamepad) is
    // read with the first entry's axes.
    UPROPERTY(Config, EditAnywhere, Category = "Radio")
    TArray<FRadioAxisLayout> Radios;

    // The layout for a joystick with these IDs; nullptr if it isn't one of Radios.
    const FRadioAxisLayout* Find(uint16 Vendor, uint16 Product) const;
};
