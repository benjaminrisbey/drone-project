#pragma once

// Where the sticks come from: the radio, read as a joystick. Which axis is which stick or switch
// comes from Config/DefaultRadio.ini (URadioSettings); turning the axes into sticks stays in
// sim_core (sim::rc_input_from_axes, through FDroneSimulation::SticksFromAxes).

#include "CoreMinimal.h"
#include "Templates/UniquePtr.h"

THIRD_PARTY_INCLUDES_START
#include "sim/radio.hpp"
THIRD_PARTY_INCLUDES_END

// What the radio says this frame.
struct DRONESIM_API FRadioReading {
    // Whether there's a radio to read. With none, the controller sees no radio link.
    bool bConnected = false;
    // The joystick's name, as it gives it, and the layout its axes are read with.
    FString JoystickName;
    FString LayoutName;
    sim::AxisLayout Layout;
    // Every axis, -1 .. +1, in the order the joystick reports them.
    TArray<float> Axes;
};

class DRONESIM_API FRadioSource {
public:
    FRadioSource() = default;
    virtual ~FRadioSource() = default;
    FRadioSource(const FRadioSource&) = delete;
    FRadioSource& operator=(const FRadioSource&) = delete;
    FRadioSource(FRadioSource&&) = delete;
    FRadioSource& operator=(FRadioSource&&) = delete;

    // The radio as it is now. Called once a frame, on the game thread.
    virtual FRadioReading Read() = 0;
};

// The radio as a joystick. On Linux that's SDL3's joystick API, the SDL Unreal itself runs: raw
// axes by number, with no gamepad mapping, so a firmware update that changes the radio's version
// number can't silence it. It reads the Boxer over USB (EdgeTX's joystick) and over Bluetooth (its
// ExpressLRS module's BLE Joystick mode, whose axes come in another order) alike.
//
// Which joystick: the newest one Config/DefaultRadio.ini lists; failing that, the newest that
// isn't a gamepad, read with the first entry's axes. It looks again every second, and at once if
// the radio goes.
//
// Elsewhere there's no radio yet (Windows needs our own copy of SDL3): Read says so.
DRONESIM_API TUniquePtr<FRadioSource> MakeJoystickRadioSource();

// Fills in Reading's LayoutName and Layout for a joystick with these IDs: its entry in
// Config/DefaultRadio.ini, or the first entry's axes if it has none.
DRONESIM_API void ChooseRadioLayout(uint16 VendorId, uint16 ProductId, FRadioReading& Reading);
