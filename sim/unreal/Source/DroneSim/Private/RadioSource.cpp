// The radio, read with SDL3's joystick API: RadioSource.h says what it does.

#include "RadioSource.h"

#include "DroneSim.h"
#include "DroneSimSettings.h"
#include "HAL/PlatformTime.h"

#if DRONESIM_WITH_SDL3
THIRD_PARTY_INCLUDES_START
#include <SDL3/SDL.h>
THIRD_PARTY_INCLUDES_END
#endif

void ChooseRadioLayout(uint16 VendorId, uint16 ProductId, FRadioReading& Reading) {
    const URadioSettings* Settings = GetDefault<URadioSettings>();
    const FRadioAxisLayout* Layout = Settings->Find(VendorId, ProductId);
    if (Layout != nullptr) {
        Reading.LayoutName = Layout->Name;
    } else if (!Settings->Radios.IsEmpty()) {
        Layout = &Settings->Radios[0];
        Reading.LayoutName =
            FString::Printf(TEXT("%s's axes (%04x:%04x isn't in DefaultRadio.ini)"), *Layout->Name,
                            VendorId, ProductId);
    } else {
        Reading.LayoutName = TEXT("axes 0 to 5 in turn (DefaultRadio.ini lists no radios)");
        Reading.Layout = sim::AxisLayout{};
        return;
    }
    Reading.Layout = sim::AxisLayout{.roll = Layout->Roll,
                                     .pitch = Layout->Pitch,
                                     .throttle = Layout->Throttle,
                                     .yaw = Layout->Yaw,
                                     .arm = Layout->Arm,
                                     .mode = Layout->Mode};
}

namespace {

#if DRONESIM_WITH_SDL3

// How often to look for a better joystick than the one being read (a known radio plugged in after
// some other joystick was picked).
constexpr double kRescanS = 1.0;

class FSdlRadioSource final : public FRadioSource {
public:
    // Unreal has started SDL's joysticks already, in the editor and the game; this counts us in
    // (SDL counts each start against a stop), and starts them for a program that hasn't.
    FSdlRadioSource() : bSdlReady(SDL_InitSubSystem(SDL_INIT_JOYSTICK)) {
        if (!bSdlReady) {
            UE_LOG(LogDroneSim, Warning, TEXT("No radio: SDL's joysticks wouldn't start (%hs)."),
                   SDL_GetError());
        }
    }

    ~FSdlRadioSource() override {
        Close();
        if (bSdlReady) {
            SDL_QuitSubSystem(SDL_INIT_JOYSTICK);
        }
    }

    FSdlRadioSource(const FSdlRadioSource&) = delete;
    FSdlRadioSource& operator=(const FSdlRadioSource&) = delete;
    FSdlRadioSource(FSdlRadioSource&&) = delete;
    FSdlRadioSource& operator=(FSdlRadioSource&&) = delete;

    FRadioReading Read() override {
        if (!bSdlReady) {
            return {};
        }
        // Unreal's message loop updates the joysticks too, but not before our step: read them
        // now, so the sticks are this frame's.
        SDL_UpdateJoysticks();
        if (Joystick != nullptr && !SDL_JoystickConnected(Joystick)) {
            UE_LOG(LogDroneSim, Log, TEXT("Radio: %s has gone."), *Current.JoystickName);
            Close();
        }
        const double Now = FPlatformTime::Seconds();
        if (Joystick == nullptr || Now >= NextScanS) {
            Scan();
            NextScanS = Now + kRescanS;
        }
        if (Joystick == nullptr) {
            return {};
        }
        FRadioReading Reading = Current;
        const int Count = SDL_GetNumJoystickAxes(Joystick);
        Reading.Axes.SetNum(FMath::Max(Count, 0));
        for (int Axis = 0; Axis < Count; ++Axis) {
            Reading.Axes[Axis] = FMath::Clamp(
                static_cast<float>(SDL_GetJoystickAxis(Joystick, Axis)) / SDL_JOYSTICK_AXIS_MAX,
                -1.0F, 1.0F);
        }
        Reading.bConnected = true;
        return Reading;
    }

private:
    // Opens the joystick to read, if it isn't the one open already.
    void Scan() {
        const URadioSettings* Settings = GetDefault<URadioSettings>();
        int Count = 0;
        SDL_JoystickID* Ids = SDL_GetJoysticks(&Count);
        SDL_JoystickID Best = 0; // SDL counts joysticks from 1, newest highest
        bool bBestKnown = false;
        for (int I = 0; I < Count; ++I) {
            const SDL_JoystickID Id = Ids[I];
            const bool bKnown = Settings->Find(SDL_GetJoystickVendorForID(Id),
                                               SDL_GetJoystickProductForID(Id)) != nullptr;
            if (!bKnown && SDL_IsGamepad(Id)) {
                continue;
            }
            if (Best == 0 || (bKnown && !bBestKnown) || (bKnown == bBestKnown && Id > Best)) {
                Best = Id;
                bBestKnown = bKnown;
            }
        }
        SDL_free(Ids);

        if (Joystick != nullptr && SDL_GetJoystickID(Joystick) == Best) {
            return;
        }
        Close();
        if (Best == 0) {
            return;
        }
        Joystick = SDL_OpenJoystick(Best);
        if (Joystick == nullptr) {
            UE_LOG(LogDroneSim, Warning, TEXT("Radio: couldn't open joystick %u (%hs)."),
                   static_cast<uint32>(Best), SDL_GetError());
            return;
        }
        Current = FRadioReading{};
        const char* Name = SDL_GetJoystickName(Joystick);
        Current.JoystickName = Name != nullptr ? UTF8_TO_TCHAR(Name) : TEXT("a joystick");
        ChooseRadioLayout(SDL_GetJoystickVendor(Joystick), SDL_GetJoystickProduct(Joystick),
                          Current);
        UE_LOG(LogDroneSim, Log, TEXT("Radio: %s, %d axes, read as %s."), *Current.JoystickName,
               SDL_GetNumJoystickAxes(Joystick), *Current.LayoutName);
    }

    void Close() {
        if (Joystick != nullptr) {
            SDL_CloseJoystick(Joystick);
            Joystick = nullptr;
        }
        Current = FRadioReading{};
    }

    bool bSdlReady = false;
    SDL_Joystick* Joystick = nullptr;
    FRadioReading Current; // the open joystick's name and layout
    double NextScanS = 0.0;
};

#else

class FNoRadioSource final : public FRadioSource {
public:
    FRadioReading Read() override {
        return {};
    }
};

#endif

} // namespace

TUniquePtr<FRadioSource> MakeJoystickRadioSource() {
#if DRONESIM_WITH_SDL3
    return MakeUnique<FSdlRadioSource>();
#else
    return MakeUnique<FNoRadioSource>();
#endif
}
