// The radio's checks, without the radio. sim/unreal/README.md says what each test checks; flying
// with the real Boxer is a checklist there.

#include "CoreMinimal.h"
#include "DroneSimSettings.h"
#include "DroneSimulation.h"
#include "Misc/AutomationTest.h"
#include "RadioSource.h"

#if DRONESIM_WITH_SDL3
THIRD_PARTY_INCLUDES_START
#include <SDL3/SDL.h>
THIRD_PARTY_INCLUDES_END
#endif

#if WITH_DEV_AUTOMATION_TESTS

namespace DroneSimRadioTest {

constexpr uint16 kUsbVendor = 0x1209; // EdgeTX's joystick (pid.codes)
constexpr uint16 kUsbProduct = 0x4f54;
constexpr uint16 kBluetoothVendor = 0xe502; // ExpressLRS's BLE Joystick
constexpr uint16 kBluetoothProduct = 0xbbab;

// One moment's sticks and switches, as the radio's channels send them: each -1 .. +1.
struct FChannels {
    float Roll = 0.0F;
    float Pitch = 0.0F;
    float Throttle = -1.0F; // -1 is throttle down
    float Yaw = 0.0F;
    float Arm = -1.0F;  // -1 off, +1 on
    float Mode = -1.0F; // -1 angle, 0 acro, +1 acro and return to home (fc::mode_from_switch)
};

const FRadioAxisLayout* UsbBoxer() {
    return GetDefault<URadioSettings>()->Find(kUsbVendor, kUsbProduct);
}

const FRadioAxisLayout* BluetoothBoxer() {
    return GetDefault<URadioSettings>()->Find(kBluetoothVendor, kBluetoothProduct);
}

// The axes a radio sends for Channels, in Layout's order: AxisCount of them, the rest at 0.
TArray<float> AxesFor(const FChannels& Channels, const FRadioAxisLayout& Layout,
                      int32 AxisCount = 8) {
    TArray<float> Axes;
    Axes.Init(0.0F, AxisCount);
    Axes[Layout.Roll] = Channels.Roll;
    Axes[Layout.Pitch] = Channels.Pitch;
    Axes[Layout.Throttle] = Channels.Throttle;
    Axes[Layout.Yaw] = Channels.Yaw;
    Axes[Layout.Arm] = Channels.Arm;
    Axes[Layout.Mode] = Channels.Mode;
    return Axes;
}

// The pilot's input from a joystick with these IDs sending Axes, read as the game reads it.
fc::RcInput SticksFrom(uint16 Vendor, uint16 Product, const TArray<float>& Axes) {
    FRadioReading Reading;
    ChooseRadioLayout(Vendor, Product, Reading);
    return FDroneSimulation::SticksFromAxes(Axes, Reading.Layout);
}

bool SameSticks(const fc::RcInput& A, const fc::RcInput& B, float Tolerance = 1e-6F) {
    return FMath::IsNearlyEqual(A.roll, B.roll, Tolerance) &&
           FMath::IsNearlyEqual(A.pitch, B.pitch, Tolerance) &&
           FMath::IsNearlyEqual(A.yaw, B.yaw, Tolerance) &&
           FMath::IsNearlyEqual(A.throttle, B.throttle, Tolerance) &&
           A.arm_switch == B.arm_switch && A.rth_switch == B.rth_switch && A.mode == B.mode;
}

FString Describe(const fc::RcInput& Sticks) {
    return FString::Printf(TEXT("roll %.3f, pitch %.3f, yaw %.3f, throttle %.3f, ARM %s, %s%s"),
                           Sticks.roll, Sticks.pitch, Sticks.yaw, Sticks.throttle,
                           Sticks.arm_switch ? TEXT("on") : TEXT("off"),
                           Sticks.mode == fc::Mode::Acro ? TEXT("acro") : TEXT("angle"),
                           Sticks.rth_switch ? TEXT(", return to home") : TEXT(""));
}

} // namespace DroneSimRadioTest

using namespace DroneSimRadioTest;

// --- Config/DefaultRadio.ini
// ----------------------------------------------------------------------

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRadioLayoutsFromConfigTest, "DroneSim.Radio.LayoutsFromConfig",
                                 EAutomationTestFlags_ApplicationContextMask |
                                     EAutomationTestFlags::ProductFilter)

bool FRadioLayoutsFromConfigTest::RunTest(const FString& Parameters) {
    const URadioSettings* Settings = GetDefault<URadioSettings>();
    TestTrue(TEXT("DefaultRadio.ini lists the Boxer over USB and over Bluetooth"),
             Settings->Radios.Num() >= 2);

    const FRadioAxisLayout* Usb = UsbBoxer();
    if (TestNotNull(TEXT("The Boxer over USB (1209:4f54) is listed"), Usb)) {
        // EdgeTX's joystick sends the channels in turn: sticks 1 to 4, then ARM and MODE.
        TestTrue(TEXT("Over USB, the axes come in the channels' order"),
                 Usb->Roll == 0 && Usb->Pitch == 1 && Usb->Throttle == 2 && Usb->Yaw == 3 &&
                     Usb->Arm == 4 && Usb->Mode == 5);
    }
    const FRadioAxisLayout* Bluetooth = BluetoothBoxer();
    if (TestNotNull(TEXT("The Boxer over Bluetooth (e502:bbab) is listed"), Bluetooth)) {
        // ExpressLRS's BLE Joystick sends roll, pitch, ARM, throttle, yaw, MODE.
        TestTrue(TEXT("Over Bluetooth, the axes come in the BLE Joystick's order"),
                 Bluetooth->Roll == 0 && Bluetooth->Pitch == 1 && Bluetooth->Arm == 2 &&
                     Bluetooth->Throttle == 3 && Bluetooth->Yaw == 4 && Bluetooth->Mode == 5);
    }
    if (Usb == nullptr || Bluetooth == nullptr) {
        return false;
    }

    // What the game reads each with.
    FRadioReading Reading;
    ChooseRadioLayout(kUsbVendor, kUsbProduct, Reading);
    TestEqual(TEXT("Over USB the game says which layout it reads"), Reading.LayoutName, Usb->Name);
    TestTrue(TEXT("and reads the throttle and ARM from axes 2 and 4"),
             Reading.Layout.throttle == 2 && Reading.Layout.arm == 4);
    ChooseRadioLayout(kBluetoothVendor, kBluetoothProduct, Reading);
    TestEqual(TEXT("Over Bluetooth too"), Reading.LayoutName, Bluetooth->Name);
    TestTrue(TEXT("and reads the throttle and ARM from axes 3 and 2"),
             Reading.Layout.throttle == 3 && Reading.Layout.arm == 2);

    // A joystick the file doesn't list: the first entry's axes, and a name that says so.
    ChooseRadioLayout(0x1234, 0x5678, Reading);
    TestTrue(TEXT("An unlisted joystick is read with the first entry's axes"),
             Reading.Layout.roll == Settings->Radios[0].Roll &&
                 Reading.Layout.throttle == Settings->Radios[0].Throttle &&
                 Reading.Layout.arm == Settings->Radios[0].Arm);
    TestTrue(TEXT("and the screen says it isn't listed"),
             Reading.LayoutName.Contains(TEXT("1234:5678 isn't in DefaultRadio.ini")));

    // IDs are hex, in either case.
    FRadioAxisLayout Upper;
    Upper.VendorId = TEXT("E502");
    Upper.ProductId = TEXT("BBAB");
    TestTrue(TEXT("IDs match in capitals too"), Upper.Matches(kBluetoothVendor, kBluetoothProduct));
    TestFalse(TEXT("and only their own"), Upper.Matches(kUsbVendor, kUsbProduct));
    return true;
}

// --- Over USB and over Bluetooth -----------------------------------------------------------------

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FUsbAndBluetoothFlyTheSameTest,
                                 "DroneSim.Radio.UsbAndBluetoothFlyTheSame",
                                 EAutomationTestFlags_ApplicationContextMask |
                                     EAutomationTestFlags::ProductFilter)

bool FUsbAndBluetoothFlyTheSameTest::RunTest(const FString& Parameters) {
    const FRadioAxisLayout* Usb = UsbBoxer();
    const FRadioAxisLayout* Bluetooth = BluetoothBoxer();
    if (!TestNotNull(TEXT("DefaultRadio.ini lists the Boxer over USB"), Usb) ||
        !TestNotNull(TEXT("and over Bluetooth"), Bluetooth)) {
        return false;
    }

    // Sticks and switches as a pilot sets them: on the pad, armed in acro, flying in angle mode,
    // and everything at full.
    FChannels OnThePad;
    FChannels ArmedAcro;
    ArmedAcro.Arm = 1.0F;
    ArmedAcro.Mode = 0.0F;
    FChannels Flying;
    Flying.Roll = 0.5F;
    Flying.Pitch = -0.25F;
    Flying.Throttle = 0.2F;
    Flying.Yaw = 0.1F;
    Flying.Arm = 1.0F;
    Flying.Mode = -1.0F;
    FChannels Full;
    Full.Roll = 1.0F;
    Full.Pitch = 1.0F;
    Full.Throttle = 1.0F;
    Full.Yaw = -1.0F;
    Full.Arm = 1.0F;
    Full.Mode = 1.0F;

    for (const FChannels& Channels : {OnThePad, ArmedAcro, Flying, Full}) {
        const fc::RcInput OverUsb = SticksFrom(kUsbVendor, kUsbProduct, AxesFor(Channels, *Usb));
        const fc::RcInput OverBluetooth =
            SticksFrom(kBluetoothVendor, kBluetoothProduct, AxesFor(Channels, *Bluetooth));
        TestTrue(FString::Printf(TEXT("The same input over USB and Bluetooth: %s, and %s"),
                                 *Describe(OverUsb), *Describe(OverBluetooth)),
                 SameSticks(OverUsb, OverBluetooth));
    }

    // What the channels mean, to be sure the input is right and not only the same.
    const fc::RcInput Pad =
        SticksFrom(kBluetoothVendor, kBluetoothProduct, AxesFor(OnThePad, *Bluetooth));
    TestTrue(TEXT("On the pad: throttle down, ARM off, MODE down: angle mode"),
             Pad.throttle == 0.0F && !Pad.arm_switch && Pad.mode == fc::Mode::Angle);
    const fc::RcInput Armed =
        SticksFrom(kBluetoothVendor, kBluetoothProduct, AxesFor(ArmedAcro, *Bluetooth));
    TestTrue(TEXT("Armed, MODE in the middle: acro"),
             Armed.arm_switch && Armed.mode == fc::Mode::Acro && !Armed.rth_switch);
    const fc::RcInput Fly =
        SticksFrom(kBluetoothVendor, kBluetoothProduct, AxesFor(Flying, *Bluetooth));
    TestTrue(TEXT("Flying: rolling right, pitching back, 60 % throttle, ARM on, angle mode"),
             Fly.roll > 0.0F && Fly.pitch < 0.0F && FMath::IsNearlyEqual(Fly.throttle, 0.6F) &&
                 Fly.arm_switch && Fly.mode == fc::Mode::Angle && !Fly.rth_switch);
    const fc::RcInput AllFull =
        SticksFrom(kBluetoothVendor, kBluetoothProduct, AxesFor(Full, *Bluetooth));
    TestTrue(TEXT("At full: full sticks and throttle, MODE up asks for return to home"),
             AllFull.roll == 1.0F && AllFull.pitch == 1.0F && AllFull.yaw == -1.0F &&
                 AllFull.throttle == 1.0F && AllFull.rth_switch);

    // Why the layout matters: the Bluetooth axes read in the USB order put ARM on the throttle.
    const fc::RcInput Misread =
        FDroneSimulation::SticksFromAxes(AxesFor(ArmedAcro, *Bluetooth), sim::AxisLayout{});
    TestTrue(TEXT("Read in the USB order, armed on the pad over Bluetooth is full throttle"),
             Misread.throttle == 1.0F);
    return true;
}

// --- SDL3's joysticks
// -----------------------------------------------------------------------------

#if DRONESIM_WITH_SDL3

namespace DroneSimRadioTest {

// One of SDL's virtual joysticks: plugged in while this lives, unplugged when it goes.
class FVirtualJoystick {
public:
    FVirtualJoystick(const char* Name, uint16 Vendor, uint16 Product, SDL_JoystickType Type,
                     int32 AxisCount, int32 ButtonCount = 0) {
        SDL_VirtualJoystickDesc Desc;
        SDL_INIT_INTERFACE(&Desc);
        Desc.type = static_cast<Uint16>(Type);
        Desc.vendor_id = Vendor;
        Desc.product_id = Product;
        Desc.naxes = static_cast<Uint16>(AxisCount);
        Desc.nbuttons = static_cast<Uint16>(ButtonCount);
        Desc.name = Name;
        Id = SDL_AttachVirtualJoystick(&Desc);
        // Open, to move its axes; the game opens the same joystick again.
        Joystick = Id != 0 ? SDL_OpenJoystick(Id) : nullptr;
    }
    ~FVirtualJoystick() {
        Unplug();
    }
    FVirtualJoystick(const FVirtualJoystick&) = delete;
    FVirtualJoystick& operator=(const FVirtualJoystick&) = delete;
    FVirtualJoystick(FVirtualJoystick&&) = delete;
    FVirtualJoystick& operator=(FVirtualJoystick&&) = delete;

    bool IsPlugged() const {
        return Joystick != nullptr;
    }
    SDL_JoystickID GetId() const {
        return Id;
    }

    void SetAxes(const TArray<float>& Axes) {
        for (int32 Axis = 0; Axis < Axes.Num(); ++Axis) {
            SDL_SetJoystickVirtualAxis(
                Joystick, Axis,
                static_cast<Sint16>(FMath::RoundToInt(Axes[Axis] * SDL_JOYSTICK_AXIS_MAX)));
        }
    }

    void Unplug() {
        if (Joystick != nullptr) {
            SDL_CloseJoystick(Joystick);
            Joystick = nullptr;
        }
        if (Id != 0) {
            SDL_DetachVirtualJoystick(Id);
            Id = 0;
        }
    }

private:
    SDL_JoystickID Id = 0;
    SDL_Joystick* Joystick = nullptr;
};

// SDL ignores a joystick moving off centre while the program has windows but none of them has
// the keyboard, as in a test run: this lets it through while it lives, and puts SDL back after.
class FJoystickEventsInBackground {
public:
    FJoystickEventsInBackground() {
        if (const char* Was = SDL_GetHint(SDL_HINT_JOYSTICK_ALLOW_BACKGROUND_EVENTS)) {
            bHadHint = true;
            Previous = UTF8_TO_TCHAR(Was);
        }
        SDL_SetHint(SDL_HINT_JOYSTICK_ALLOW_BACKGROUND_EVENTS, "1");
    }
    ~FJoystickEventsInBackground() {
        if (bHadHint) {
            SDL_SetHint(SDL_HINT_JOYSTICK_ALLOW_BACKGROUND_EVENTS, TCHAR_TO_UTF8(*Previous));
        } else {
            SDL_ResetHint(SDL_HINT_JOYSTICK_ALLOW_BACKGROUND_EVENTS);
        }
    }
    FJoystickEventsInBackground(const FJoystickEventsInBackground&) = delete;
    FJoystickEventsInBackground& operator=(const FJoystickEventsInBackground&) = delete;
    FJoystickEventsInBackground(FJoystickEventsInBackground&&) = delete;
    FJoystickEventsInBackground& operator=(FJoystickEventsInBackground&&) = delete;

private:
    bool bHadHint = false;
    FString Previous;
};

int32 JoysticksPluggedIn() {
    int Count = 0;
    SDL_JoystickID* Ids = SDL_GetJoysticks(&Count);
    SDL_free(Ids);
    return Count;
}

// Two reads, as two frames: the first may only find the joystick.
FRadioReading ReadTwice(FRadioSource& Radio) {
    Radio.Read();
    return Radio.Read();
}

} // namespace DroneSimRadioTest

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FSdlJoysticksTest, "DroneSim.Radio.SdlJoysticks",
                                 EAutomationTestFlags_ApplicationContextMask |
                                     EAutomationTestFlags::ProductFilter)

bool FSdlJoysticksTest::RunTest(const FString& Parameters) {
    const FRadioAxisLayout* Usb = UsbBoxer();
    const FRadioAxisLayout* Bluetooth = BluetoothBoxer();
    if (!TestNotNull(TEXT("DefaultRadio.ini lists the Boxer over USB"), Usb) ||
        !TestNotNull(TEXT("and over Bluetooth"), Bluetooth)) {
        return false;
    }
    if (!SDL_InitSubSystem(SDL_INIT_JOYSTICK)) {
        AddError(FString::Printf(TEXT("SDL's joysticks won't start: %hs"), SDL_GetError()));
        return false;
    }
    const FJoystickEventsInBackground InBackground;
    // A real radio or gamepad plugged in while this runs: the checks that need none are skipped.
    const int32 RealJoysticks = JoysticksPluggedIn();
    if (RealJoysticks > 0) {
        AddInfo(FString::Printf(TEXT("%d joystick(s) already plugged in: the checks that need "
                                     "none are skipped."),
                                RealJoysticks));
    }
    TUniquePtr<FRadioSource> Radio = MakeJoystickRadioSource();

    // The Boxer over USB, flying: armed in acro.
    FChannels Channels;
    Channels.Roll = 0.5F;
    Channels.Pitch = -0.25F;
    Channels.Throttle = 0.2F;
    Channels.Yaw = 0.1F;
    Channels.Arm = 1.0F;
    Channels.Mode = 0.0F;
    const fc::RcInput Expected =
        FDroneSimulation::SticksFromAxes(AxesFor(Channels, *Usb), sim::AxisLayout{});
    {
        FVirtualJoystick UsbBoxer("Test Boxer over USB", kUsbVendor, kUsbProduct,
                                  SDL_JOYSTICK_TYPE_UNKNOWN, 8);
        if (!TestTrue(TEXT("SDL plugs in a virtual Boxer over USB"), UsbBoxer.IsPlugged())) {
            return false;
        }
        UsbBoxer.SetAxes(AxesFor(Channels, *Usb));
        FRadioReading Reading = ReadTwice(*Radio);
        TestTrue(TEXT("The game reads the Boxer over USB"),
                 Reading.bConnected && Reading.JoystickName == TEXT("Test Boxer over USB"));
        TestEqual(TEXT("with the USB layout"), Reading.LayoutName, Usb->Name);
        TestEqual(TEXT("all eight of its axes"), Reading.Axes.Num(), 8);
        const fc::RcInput OverUsb = FDroneSimulation::SticksFromAxes(Reading.Axes, Reading.Layout);
        TestTrue(FString::Printf(TEXT("The sticks over USB: %s"), *Describe(OverUsb)),
                 SameSticks(OverUsb, Expected, 1e-3F));

        // Now over Bluetooth: paired, then the USB cable pulled.
        FVirtualJoystick BluetoothBoxer("Test Boxer over Bluetooth", kBluetoothVendor,
                                        kBluetoothProduct, SDL_JOYSTICK_TYPE_UNKNOWN, 8);
        BluetoothBoxer.SetAxes(AxesFor(Channels, *Bluetooth));
        UsbBoxer.Unplug();
        Reading = ReadTwice(*Radio);
        TestTrue(TEXT("Unplugged from USB, the game reads the Boxer over Bluetooth"),
                 Reading.bConnected && Reading.JoystickName == TEXT("Test Boxer over Bluetooth"));
        TestEqual(TEXT("with the Bluetooth layout"), Reading.LayoutName, Bluetooth->Name);
        const fc::RcInput OverBluetooth =
            FDroneSimulation::SticksFromAxes(Reading.Axes, Reading.Layout);
        TestTrue(
            FString::Printf(TEXT("The same sticks over Bluetooth: %s"), *Describe(OverBluetooth)),
            SameSticks(OverBluetooth, Expected, 1e-3F));

        BluetoothBoxer.Unplug();
        Reading = ReadTwice(*Radio);
        TestFalse(TEXT("Unpaired, the game stops reading it"),
                  Reading.JoystickName == TEXT("Test Boxer over Bluetooth"));
        if (RealJoysticks == 0) {
            TestFalse(TEXT("and has no radio"), Reading.bConnected);
        }
    }

    // A gamepad isn't the radio.
    {
        FVirtualJoystick Gamepad("Test gamepad", 0x045e, 0x028e, SDL_JOYSTICK_TYPE_GAMEPAD, 6, 11);
        TestTrue(TEXT("SDL takes the virtual gamepad for a gamepad"),
                 Gamepad.IsPlugged() && SDL_IsGamepad(Gamepad.GetId()));
        const FRadioReading Reading = ReadTwice(*Radio);
        TestFalse(TEXT("The game doesn't take a gamepad for the radio"),
                  Reading.JoystickName == TEXT("Test gamepad"));
    }

    // A joystick DefaultRadio.ini doesn't list, with no radio it knows: read with the first
    // entry's axes.
    if (RealJoysticks == 0) {
        FVirtualJoystick Unknown("Test joystick", 0x1234, 0x5678, SDL_JOYSTICK_TYPE_UNKNOWN, 6);
        const FRadioReading Reading = ReadTwice(*Radio);
        TestTrue(TEXT("The game reads a joystick it doesn't know"),
                 Reading.bConnected && Reading.JoystickName == TEXT("Test joystick"));
        TestTrue(TEXT("with the first entry's axes, and says so"),
                 Reading.LayoutName.Contains(TEXT("isn't in DefaultRadio.ini")));
    }

    Radio.Reset();
    SDL_QuitSubSystem(SDL_INIT_JOYSTICK);
    return true;
}

#else

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FNoRadioHereTest, "DroneSim.Radio.NoRadioHere",
                                 EAutomationTestFlags_ApplicationContextMask |
                                     EAutomationTestFlags::ProductFilter)

bool FNoRadioHereTest::RunTest(const FString& Parameters) {
    // Until this platform has its own copy of SDL3.
    TestFalse(TEXT("No radio on this platform yet"), MakeJoystickRadioSource()->Read().bConnected);
    return true;
}

#endif // DRONESIM_WITH_SDL3

#endif // WITH_DEV_AUTOMATION_TESTS
