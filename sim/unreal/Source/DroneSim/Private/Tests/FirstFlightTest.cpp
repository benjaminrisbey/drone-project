// Checks that need the game running: each plays the test field in the editor (Play In Editor),
// with sticks the test sets in place of the radio, and checks what it sees frame by frame. The
// test field is the tests' own level, empty, with edges 100 m from the pad each way.
// sim/unreal/README.md says what each test checks.

#include "Camera/CameraComponent.h"
#include "Components/StaticMeshComponent.h"
#include "CoreMinimal.h"
#include "DroneQuad.h"
#include "DroneSimHud.h"
#include "DroneSimSettings.h"
#include "DroneSimSubsystem.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "GenericPlatform/GenericPlatformInputDeviceMapper.h"
#include "HAL/IConsoleManager.h"
#include "InputCoreTypes.h"
#include "InputKeyEventArgs.h"
#include "Misc/AutomationTest.h"
#include "RadioSource.h"

THIRD_PARTY_INCLUDES_START
#include <fc/arming.hpp>
#include <fc/quad_layout.hpp>
#include <fc/quaternion.hpp>
#include <fc/types.hpp>
#include <sim/step_clock.hpp>
THIRD_PARTY_INCLUDES_END

#include <cmath>
#include <cstddef>

// The editor's own headers. A game built without the editor has no UnrealEd to find them in
// (DroneSim.Build.cs adds it for editor builds only), and couldn't be built while these were
// among the others. Everything that uses them is under the same condition, below.
#if WITH_EDITOR
#include "Editor.h"
#include "Tests/AutomationEditorCommon.h"
#endif

#if WITH_DEV_AUTOMATION_TESTS && WITH_EDITOR

namespace DroneSimFirstFlightTest {

constexpr const TCHAR* kMap = TEXT("/Game/Maps/TestField");
constexpr double kStepTimeoutS = 10.0;
constexpr int32 kMotors = 4;

// --- The game the test plays -------------------------------------------------------------------

UWorld* PlayWorld() {
    return GEditor != nullptr ? GEditor->PlayWorld.Get() : nullptr;
}

UDroneSimSubsystem* Simulation() {
    UWorld* World = PlayWorld();
    return World != nullptr ? World->GetSubsystem<UDroneSimSubsystem>() : nullptr;
}

APlayerController* Player() {
    UWorld* World = PlayWorld();
    return World != nullptr ? World->GetFirstPlayerController() : nullptr;
}

ADroneQuad* Quad() {
    APlayerController* Controller = Player();
    return Controller != nullptr ? Cast<ADroneQuad>(Controller->GetPawn()) : nullptr;
}

ADroneSimHud* Hud() {
    APlayerController* Controller = Player();
    return Controller != nullptr ? Cast<ADroneSimHud>(Controller->GetHUD()) : nullptr;
}

const sim::SimSnapshot& Snapshot() {
    return Simulation()->GetSnapshot();
}

float MaxFps() {
    return IConsoleManager::Get().FindConsoleVariable(TEXT("t.MaxFPS"))->GetFloat();
}

void SetMaxFps(float Fps) {
    IConsoleManager::Get().FindConsoleVariable(TEXT("t.MaxFPS"))->Set(Fps, ECVF_SetByConsole);
}

// The sticks and switches the test flies with.
struct FSticks {
    float Roll = 0.0F; // -1 .. +1, as the radio's sticks
    float Pitch = 0.0F;
    float Yaw = 0.0F;
    float Throttle = 0.0F; // 0 .. 1
    bool bArm = false;
    bool bAcro = false; // else angle mode
};

// The test's sticks, read as the radio: six axes in the Boxer-over-USB order, the order
// sim::AxisLayout's defaults read.
class FScriptedRadio final : public FRadioSource {
public:
    explicit FScriptedRadio(TSharedRef<FSticks> InSticks) : Sticks(MoveTemp(InSticks)) {}

    FRadioReading Read() override {
        FRadioReading Reading;
        Reading.bConnected = true;
        Reading.JoystickName = TEXT("the test's sticks");
        Reading.LayoutName = TEXT("the Boxer over USB's axes");
        Reading.Axes = {Sticks->Roll,
                        Sticks->Pitch,
                        (2.0F * Sticks->Throttle) - 1.0F,
                        Sticks->Yaw,
                        Sticks->bArm ? 1.0F : -1.0F,
                        Sticks->bAcro ? 0.0F : -1.0F}; // MODE: middle acro, down angle mode
        return Reading;
    }

private:
    TSharedRef<FSticks> Sticks;
};

// One test's run: its steps are latent commands, one or more frames each, sharing this.
struct FRun {
    FAutomationTestBase* Test = nullptr;
    TSharedRef<FSticks> Sticks = MakeShared<FSticks>();
    // Set when a step fails: the steps after it do nothing, so the game still ends.
    bool bStopped = false;
    float MaxFpsBefore = 0.0F;

    void Fail(const FString& What) {
        Test->AddError(What);
        bStopped = true;
    }
};
using FRunRef = TSharedRef<FRun>;

// Runs Done once a frame until it returns true; fails the run after TimeoutS seconds.
void Await(const FRunRef& Run, const FString& What, TFunction<bool()> Done,
           double TimeoutS = kStepTimeoutS) {
    TSharedRef<double> StartS = MakeShared<double>(-1.0);
    ADD_LATENT_AUTOMATION_COMMAND(FFunctionLatentCommand([Run, What, Done, StartS, TimeoutS]() {
        if (Run->bStopped) {
            return true;
        }
        if (Simulation() == nullptr || Quad() == nullptr) {
            Run->Fail(What + TEXT(": the game isn't running"));
            return true;
        }
        if (*StartS < 0.0) {
            *StartS = FPlatformTime::Seconds();
        }
        if (Done()) {
            return true;
        }
        if (FPlatformTime::Seconds() - *StartS > TimeoutS) {
            Run->Fail(FString::Printf(TEXT("%s: not so after %.0f s"), *What, TimeoutS));
            return true;
        }
        return false;
    }));
}

// Runs Action once, in the next frame the run gets to.
void Do(const FRunRef& Run, TFunction<void()> Action) {
    Await(Run, TEXT("a step"), [Action]() {
        Action();
        return true;
    });
}

// Waits Frames whole frames of the game.
void AwaitFrames(const FRunRef& Run, int32 Frames) {
    TSharedRef<int32> Until = MakeShared<int32>(-1);
    Await(Run, FString::Printf(TEXT("%d frames go by"), Frames), [Until, Frames]() {
        const int32 Now = Simulation()->GetFrames();
        if (*Until < 0) {
            *Until = Now + Frames;
        }
        return Now >= *Until;
    });
}

// Opens the test field, plays it, and swaps the radio for the run's sticks.
FRunRef StartGame(FAutomationTestBase* Test) {
    FRunRef Run = MakeShared<FRun>();
    Run->Test = Test;
    Run->MaxFpsBefore = MaxFps();
    ADD_LATENT_AUTOMATION_COMMAND(FEditorLoadMap(kMap));
    ADD_LATENT_AUTOMATION_COMMAND(FStartPIECommand(false));
    TSharedRef<double> StartS = MakeShared<double>(-1.0);
    ADD_LATENT_AUTOMATION_COMMAND(FFunctionLatentCommand([Run, StartS]() {
        if (*StartS < 0.0) {
            *StartS = FPlatformTime::Seconds();
        }
        UDroneSimSubsystem* Sim = Simulation();
        if (Sim != nullptr && Quad() != nullptr && Sim->GetFrames() >= 2) {
            Sim->SetRadioSource(MakeUnique<FScriptedRadio>(Run->Sticks));
            return true;
        }
        if (FPlatformTime::Seconds() - *StartS > 60.0) {
            Run->Fail(FString::Printf(TEXT("%s didn't start playing with a quad in it"), kMap));
            return true;
        }
        return false;
    }));
    return Run;
}

// Ends the game, and waits until it has gone.
void EndGame(const FRunRef& Run) {
    ADD_LATENT_AUTOMATION_COMMAND(FEndPlayMapCommand());
    TSharedRef<double> StartS = MakeShared<double>(-1.0);
    ADD_LATENT_AUTOMATION_COMMAND(FFunctionLatentCommand([Run, StartS]() {
        if (*StartS < 0.0) {
            *StartS = FPlatformTime::Seconds();
        }
        if (PlayWorld() == nullptr) {
            return true;
        }
        if (FPlatformTime::Seconds() - *StartS > 30.0) {
            Run->Test->AddError(TEXT("The game didn't end."));
            return true;
        }
        return false;
    }));
}

// Waits for the gyro to calibrate, with the sticks down and ARM off, then arms.
void ArmOnThePad(const FRunRef& Run) {
    Await(Run, TEXT("the gyro calibrates"), []() { return Snapshot().controller.calibrated; });
    Do(Run, [Run]() { Run->Sticks->bArm = true; });
    Await(Run, TEXT("the quad arms"),
          []() { return Snapshot().controller.arm_state == fc::ArmState::Armed; });
}

// The throttle command that holds the quad's weight, level: thrust grows with the square of the
// command (sim/core/include/sim/motor.hpp), so sqrt(weight / (4 x full thrust)).
float HoverThrottle() {
    const sim::QuadParams& Params = Simulation()->GetSimulation().QuadParams();
    constexpr float kGravityMps2 = 9.80665F;
    return FMath::Sqrt(Params.mass_kg * kGravityMps2 / (4.0F * Params.max_thrust_n));
}

// Sets the throttle to climb or sink to AltitudeM and hold it there, leaning or not.
void HoldAltitude(FSticks& Sticks, float AltitudeM) {
    const sim::QuadState& State = Snapshot().quad;
    const float HeightM = -State.position_m.z;
    const float ClimbMps = -State.velocity_mps.z;
    // The share of the thrust that holds the quad up: the body's down axis, seen from above.
    const float Upright =
        FMath::Max(fc::rotate(State.attitude, fc::Vec3{.x = 0.0F, .y = 0.0F, .z = 1.0F}).z, 0.3F);
    const float Level = HoverThrottle() / FMath::Sqrt(Upright);
    Sticks.Throttle =
        FMath::Clamp(Level + (0.06F * (AltitudeM - HeightM)) - (0.08F * ClimbMps), 0.05F, 0.9F);
}

// --- Our frames, written out ---------------------------------------------------------------------
//
// North-east-down metres to Unreal's centimetres, +X north, +Y east, +Z up. Written out here
// rather than with sim::to_unreal(), so the tests check the rule itself, not only that the game
// calls the function.

FVector Cm(fc::Vec3 Ned) {
    return FVector(100.0 * Ned.x, 100.0 * Ned.y, -100.0 * Ned.z);
}

FVector Direction(fc::Vec3 Ned) {
    return FVector(Ned.x, Ned.y, -Ned.z);
}

// One of the quad's body axes (forward, right, down), as a direction in the world.
fc::Vec3 BodyAxis(fc::Quat Attitude, float Forward, float Right, float Down) {
    return fc::rotate(Attitude, fc::Vec3{.x = Forward, .y = Right, .z = Down});
}

// The horizontal field of view Unreal's camera needs to show a vertical one at 16:9.
double HorizontalFovDeg(double VerticalDeg) {
    return FMath::RadiansToDegrees(
        2.0 * FMath::Atan(FMath::Tan(FMath::DegreesToRadians(VerticalDeg) / 2.0) * 16.0 / 9.0));
}

UStaticMeshComponent* MeshNamed(ADroneQuad* Drone, const FString& Name) {
    TInlineComponentArray<UStaticMeshComponent*> Meshes(Drone);
    for (UStaticMeshComponent* Mesh : Meshes) {
        if (Mesh->GetName() == Name) {
            return Mesh;
        }
    }
    return nullptr;
}

UStaticMeshComponent* PropOf(ADroneQuad* Drone, int32 Motor) {
    return MeshNamed(Drone, FString::Printf(TEXT("Prop%d"), Motor + 1));
}

const TCHAR* ViewName(EDroneView View) {
    switch (View) {
    case EDroneView::Chase:
        return TEXT("chase");
    case EDroneView::Fpv:
        return TEXT("FPV");
    }
    return TEXT("?");
}

// The camera looks at the quad's centre from where it is.
void CheckCameraWatchesQuad(FAutomationTestBase* Test, const TCHAR* View) {
    const UCameraComponent* Camera = Quad()->GetCamera();
    const FVector ToQuad =
        (Cm(Snapshot().quad.position_m) - Camera->GetComponentLocation()).GetSafeNormal();
    Test->TestTrue(FString::Printf(TEXT("The %s camera looks at the quad"), View),
                   Camera->GetForwardVector().Equals(ToQuad, 1e-3));
}

// --- The keyboard --------------------------------------------------------------------------------

// Presses Key and lets it go a few frames later, through the player's input, as the keyboard
// would.
void PressKey(const FRunRef& Run, const FKey& Key) {
    auto Send = [Key](EInputEvent Event) {
        const FInputDeviceId Keyboard = IPlatformInputDeviceMapper::Get().GetDefaultInputDevice();
        Player()->InputKey(FInputKeyEventArgs::CreateSimulated(
            Key, Event, Event == IE_Pressed ? 1.0F : 0.0F, -1, Keyboard));
    };
    Do(Run, [Send]() { Send(IE_Pressed); });
    AwaitFrames(Run, 2);
    Do(Run, [Send]() { Send(IE_Released); });
    AwaitFrames(Run, 2);
}

} // namespace DroneSimFirstFlightTest

using namespace DroneSimFirstFlightTest;

// --- 8000 steps a second at any frame rate ------------------------------------------------------

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FStepsPerSecondTest, "DroneSim.FirstFlight.StepsPerSecond",
                                 EAutomationTestFlags::EditorContext |
                                     EAutomationTestFlags::ProductFilter)

bool FStepsPerSecondTest::RunTest(const FString& Parameters) {
    const FRunRef Run = StartGame(this);
    // 0: no limit.
    for (const float Limit : {30.0F, 60.0F, 144.0F, 0.0F}) {
        const FString At = Limit > 0.0F ? FString::Printf(TEXT("At %.0f frames/s"), Limit)
                                        : FString(TEXT("With no limit"));
        struct FWindow {
            double StartS = 0.0;
            int32 StartSteps = 0;
            int32 StartFrames = 0;
        };
        TSharedRef<FWindow> Window = MakeShared<FWindow>();
        Do(Run, [Limit]() { SetMaxFps(Limit); });
        Await(Run, TEXT("the frame rate settles"), [Window]() {
            if (Window->StartS == 0.0) {
                Window->StartS = FPlatformTime::Seconds();
            }
            return FPlatformTime::Seconds() - Window->StartS > 1.5;
        });
        Do(Run, [Window]() {
            Window->StartS = FPlatformTime::Seconds();
            Window->StartSteps = Snapshot().total_steps;
            Window->StartFrames = Simulation()->GetFrames();
        });
        Await(Run, TEXT("two seconds go by"),
              [Window]() { return FPlatformTime::Seconds() - Window->StartS >= 2.0; });
        Do(Run, [this, Window, At]() {
            const double Seconds = FPlatformTime::Seconds() - Window->StartS;
            const double StepsPerS = (Snapshot().total_steps - Window->StartSteps) / Seconds;
            const double FramesPerS = (Simulation()->GetFrames() - Window->StartFrames) / Seconds;
            AddInfo(FString::Printf(TEXT("%s: %.1f frames/s, %.1f steps/s."), *At, FramesPerS,
                                    StepsPerS));
            TestNearlyEqual(At + TEXT(", steps a second"), StepsPerS,
                            static_cast<double>(sim::kStepHz), 0.015 * sim::kStepHz);
        });
    }
    // Not a step of the run, which a failure stops: the editor gets its own limit back whatever
    // happened.
    ADD_LATENT_AUTOMATION_COMMAND(FFunctionLatentCommand([Run]() {
        SetMaxFps(Run->MaxFpsBefore);
        return true;
    }));
    EndGame(Run);
    return true;
}

// --- The quad as the snapshot has it
// --------------------------------------------------------------

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FQuadShowsTheSnapshotTest,
                                 "DroneSim.FirstFlight.QuadShowsTheSnapshot",
                                 EAutomationTestFlags::EditorContext |
                                     EAutomationTestFlags::ProductFilter)

bool FQuadShowsTheSnapshotTest::RunTest(const FString& Parameters) {
    const FRunRef Run = StartGame(this);

    Do(Run, [this]() {
        ADroneQuad* Drone = Quad();
        const UStaticMeshComponent* Body = MeshNamed(Drone, TEXT("Body"));
        TestTrue(TEXT("The quad's body is the imported model"),
                 Body != nullptr && Body->GetStaticMesh() != nullptr &&
                     Body->GetStaticMesh()->GetName() == TEXT("SM_Quad"));
        for (int32 Motor = 0; Motor < kMotors; ++Motor) {
            const UStaticMeshComponent* Prop = PropOf(Drone, Motor);
            TestTrue(FString::Printf(TEXT("Motor %d's prop is Prop_00%d"), Motor + 1, Motor + 1),
                     Prop != nullptr && Prop->GetStaticMesh() != nullptr &&
                         Prop->GetStaticMesh()->GetName() ==
                             FString::Printf(TEXT("Prop_%03d"), Motor + 1));
        }
        TestEqual(TEXT("The game starts in the chase view"), Drone->GetView(), EDroneView::Chase);
    });

    // Fly it off the pad, leaning and turning, so its pose has something in every axis.
    ArmOnThePad(Run);
    Await(Run, TEXT("the quad climbs, leans and turns"), [Run]() {
        FSticks& Sticks = *Run->Sticks;
        HoldAltitude(Sticks, 3.0F);
        Sticks.Roll = 0.3F;
        Sticks.Pitch = -0.2F;
        Sticks.Yaw = 0.5F;
        const sim::QuadState& State = Snapshot().quad;
        const fc::Euler Angles = fc::to_euler(State.attitude);
        return -State.position_m.z > 1.5F && FMath::Abs(Angles.yaw_rad) > 0.3F;
    });

    // Where the quad stands and which way it faces.
    Do(Run, [this]() {
        const ADroneQuad* Drone = Quad();
        const sim::QuadState& State = Snapshot().quad;
        AddInfo(FString::Printf(TEXT("Checked at %.2f m north, %.2f m east, %.2f m up."),
                                State.position_m.x, State.position_m.y, -State.position_m.z));
        TestTrue(TEXT("The quad stands where the snapshot has it"),
                 Drone->GetActorLocation().Equals(Cm(State.position_m), 0.01));
        TestTrue(TEXT("Its nose points along the body's forward axis"),
                 Drone->GetActorForwardVector().Equals(
                     Direction(BodyAxis(State.attitude, 1.0F, 0.0F, 0.0F)), 1e-4));
        TestTrue(TEXT("Its right points along the body's right axis"),
                 Drone->GetActorRightVector().Equals(
                     Direction(BodyAxis(State.attitude, 0.0F, 1.0F, 0.0F)), 1e-4));
        TestTrue(TEXT("Its top points against the body's down axis"),
                 Drone->GetActorUpVector().Equals(
                     Direction(BodyAxis(State.attitude, 0.0F, 0.0F, -1.0F)), 1e-4));

        // Each prop at its motor (Betaflight's order), a little above the centre the physics
        // moves, and turned about the quad's own up axis only.
        const FDroneSimulation& Simulation = DroneSimFirstFlightTest::Simulation()->GetSimulation();
        for (int32 Motor = 0; Motor < kMotors; ++Motor) {
            const UStaticMeshComponent* Prop = PropOf(Quad(), Motor);
            const FVector Hub = Prop->GetRelativeLocation(); // on the quad: forward, right, up
            const fc::MotorPlacement& Layout = fc::kQuadX[static_cast<std::size_t>(Motor)];
            const fc::Vec3 MotorM = Simulation.MotorPositionM(Motor);
            TestTrue(FString::Printf(TEXT("Motor %d's prop is at its motor"), Motor + 1),
                     FMath::Sign(Hub.X) == FMath::Sign(Layout.forward) &&
                         FMath::Sign(Hub.Y) == FMath::Sign(Layout.right) &&
                         FMath::IsNearlyEqual(Hub.X, 100.0 * MotorM.x, 0.01) &&
                         FMath::IsNearlyEqual(Hub.Y, 100.0 * MotorM.y, 0.01) &&
                         FMath::IsNearlyEqual(Hub.Z, 2.7, 0.01));
            const FRotator Turn = Prop->GetRelativeRotation();
            TestTrue(FString::Printf(TEXT("Motor %d's prop turns flat"), Motor + 1),
                     FMath::IsNearlyZero(Turn.Pitch, 1e-3) && FMath::IsNearlyZero(Turn.Roll, 1e-3));
        }
    });

    // The props stand still while the simulation is paused, and turn again when it runs on.
    struct FProps {
        float AnglesDeg[kMotors] = {};
    };
    TSharedRef<FProps> Paused = MakeShared<FProps>();
    Do(Run, []() { Simulation()->TogglePause(); });
    Await(Run, TEXT("the simulation pauses"), []() { return Snapshot().paused; });
    AwaitFrames(Run, 2);
    Do(Run, [Paused]() {
        for (int32 Motor = 0; Motor < kMotors; ++Motor) {
            Paused->AnglesDeg[Motor] = Quad()->GetPropAngleDeg(Motor);
        }
    });
    AwaitFrames(Run, 3);
    Do(Run, [this, Paused]() {
        for (int32 Motor = 0; Motor < kMotors; ++Motor) {
            TestEqual(FString::Printf(TEXT("Paused, motor %d's prop stands still"), Motor + 1),
                      Quad()->GetPropAngleDeg(Motor), Paused->AnglesDeg[Motor]);
            TestTrue(FString::Printf(TEXT("Motor %d spins"), Motor + 1),
                     Snapshot().rotor_speeds[static_cast<std::size_t>(Motor)] > 0.1F);
        }
        Simulation()->TogglePause();
    });
    Await(Run, TEXT("the simulation runs again"), []() { return !Snapshot().paused; });
    Await(Run, TEXT("every prop turns again"), [Paused]() {
        for (int32 Motor = 0; Motor < kMotors; ++Motor) {
            const float Turned =
                FMath::UnwindDegrees(Quad()->GetPropAngleDeg(Motor) - Paused->AnglesDeg[Motor]);
            if (FMath::Abs(Turned) < 0.01F) {
                return false;
            }
        }
        return true;
    });

    // Each camera view, in the order C goes through them.
    Do(Run, [this]() {
        TestEqual(TEXT("The chase view comes first"), Quad()->GetView(), EDroneView::Chase);
        const UCameraComponent* Camera = Quad()->GetCamera();
        const sim::QuadState& State = Snapshot().quad;
        const float Yaw = fc::to_euler(State.attitude).yaw_rad;
        const fc::Vec3 Eye{.x = State.position_m.x - (2.5F * std::cos(Yaw)),
                           .y = State.position_m.y - (2.5F * std::sin(Yaw)),
                           .z = State.position_m.z - 0.9F};
        TestTrue(TEXT("The chase camera follows 2.5 m behind the quad and 0.9 m above it"),
                 Camera->GetComponentLocation().Equals(Cm(Eye), 0.01));
        CheckCameraWatchesQuad(this, TEXT("chase"));
        TestNearlyEqual(TEXT("The chase camera's field of view"),
                        static_cast<double>(Camera->FieldOfView), HorizontalFovDeg(60.0), 0.01);
        TestFalse(TEXT("The chase view shows the quad"),
                  MeshNamed(Quad(), TEXT("Body"))->bHiddenInGame);
        Quad()->NextView();
    });
    AwaitFrames(Run, 1);
    Do(Run, [this]() {
        TestEqual(TEXT("The FPV view is next"), Quad()->GetView(), EDroneView::Fpv);
        const UCameraComponent* Camera = Quad()->GetCamera();
        const sim::QuadState& State = Snapshot().quad;
        const float Tilt =
            FMath::DegreesToRadians(GetDefault<UDroneSimSettings>()->FpvCameraTiltDeg);
        const fc::Vec3 Lens = State.position_m + BodyAxis(State.attitude, 0.06F, 0.0F, -0.02F);
        TestTrue(TEXT("The FPV camera sits on the quad's nose"),
                 Camera->GetComponentLocation().Equals(Cm(Lens), 0.01));
        TestTrue(
            TEXT("The FPV camera looks ahead, tilted up by the setting"),
            Camera->GetForwardVector().Equals(
                Direction(BodyAxis(State.attitude, std::cos(Tilt), 0.0F, -std::sin(Tilt))), 1e-4));
        TestTrue(TEXT("The FPV camera is level with the quad's right axis"),
                 Camera->GetRightVector().Equals(
                     Direction(BodyAxis(State.attitude, 0.0F, 1.0F, 0.0F)), 1e-4));
        TestNearlyEqual(TEXT("The FPV camera's field of view"),
                        static_cast<double>(Camera->FieldOfView), HorizontalFovDeg(80.0), 0.01);
        TestTrue(TEXT("The FPV view hides the quad's body"),
                 MeshNamed(Quad(), TEXT("Body"))->bHiddenInGame);
        for (int32 Motor = 0; Motor < kMotors; ++Motor) {
            TestTrue(FString::Printf(TEXT("The FPV view hides motor %d's prop"), Motor + 1),
                     PropOf(Quad(), Motor)->bHiddenInGame);
        }
        Quad()->NextView();
    });
    AwaitFrames(Run, 1);
    Do(Run, [this]() {
        TestEqual(TEXT("After FPV, the chase view again"), Quad()->GetView(), EDroneView::Chase);
        TestFalse(TEXT("Out of FPV, the quad shows again"),
                  MeshNamed(Quad(), TEXT("Body"))->bHiddenInGame);
    });
    EndGame(Run);
    return true;
}

// --- Past the map's edge
// --------------------------------------------------------------------------

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FLeavingTheMapTest, "DroneSim.FirstFlight.LeavingTheMap",
                                 EAutomationTestFlags::EditorContext |
                                     EAutomationTestFlags::ProductFilter)

bool FLeavingTheMapTest::RunTest(const FString& Parameters) {
    const FRunRef Run = StartGame(this);
    ArmOnThePad(Run);

    // Climb to 8 m, then lean right at full stick, in angle mode, and fly east until the edge,
    // 100 m out.
    TSharedRef<float> FarthestEastM = MakeShared<float>(0.0F);
    Await(
        Run, TEXT("the quad flies east past the map's edge"),
        [Run, FarthestEastM]() {
            if (Simulation()->GetLeftMapNoteSeconds() > 0.0F) {
                return true;
            }
            const sim::QuadState& State = Snapshot().quad;
            *FarthestEastM = FMath::Max(*FarthestEastM, State.position_m.y);
            FSticks& Sticks = *Run->Sticks;
            HoldAltitude(Sticks, 8.0F);
            Sticks.Roll = -State.position_m.z > 6.0F ? 1.0F : 0.0F;
            return false;
        },
        40.0);
    Do(Run, [this, Run, FarthestEastM]() {
        const sim::SimSnapshot& After = Snapshot();
        AddInfo(FString::Printf(TEXT("The quad got %.1f m east before it was put back."),
                                *FarthestEastM));
        TestTrue(TEXT("The quad flew out to the map's edge"), *FarthestEastM > 95.0F);
        TestTrue(TEXT("It's back on the pad"),
                 Cm(After.quad.position_m).Equals(FVector::ZeroVector, 1.0) &&
                     After.quad.on_ground);
        TestTrue(TEXT("It's at rest"), Cm(After.quad.velocity_mps).IsNearlyZero(1.0));
        TestEqual(TEXT("It's disarmed"), After.controller.arm_state, fc::ArmState::Disarmed);
        TestTrue(TEXT("The quad on screen is back on the pad"),
                 Quad()->GetActorLocation().Equals(FVector::ZeroVector, 1.0));
        TestTrue(TEXT("The screen says so"), Simulation()->GetLeftMapNoteSeconds() > 2.5F);
        // The pilot lets go: throttle down, ARM still on.
        Run->Sticks->Throttle = 0.0F;
        Run->Sticks->Roll = 0.0F;
    });
    // It stays disarmed with ARM left on, until ARM goes off and on again.
    AwaitFrames(Run, 20);
    Do(Run, [this, Run]() {
        TestEqual(TEXT("With ARM left on, it stays disarmed"), Snapshot().controller.arm_state,
                  fc::ArmState::Disarmed);
        Run->Sticks->bArm = false;
    });
    // The reset starts the controller afresh: its gyro calibrates again before it arms.
    Await(Run, TEXT("the gyro calibrates again"),
          []() { return Snapshot().controller.calibrated; });
    Do(Run, [Run]() { Run->Sticks->bArm = true; });
    Await(Run, TEXT("ARM off and on again arms it"),
          []() { return Snapshot().controller.arm_state == fc::ArmState::Armed; });
    EndGame(Run);
    return true;
}

// --- The keys
// -------------------------------------------------------------------------------------

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FKeysTest, "DroneSim.FirstFlight.Keys",
                                 EAutomationTestFlags::EditorContext |
                                     EAutomationTestFlags::ProductFilter)

bool FKeysTest::RunTest(const FString& Parameters) {
    const FRunRef Run = StartGame(this);

    // C goes round the camera views.
    for (const EDroneView View : {EDroneView::Fpv, EDroneView::Chase}) {
        PressKey(Run, EKeys::C);
        Await(Run, FString::Printf(TEXT("C changes to the %s view"), ViewName(View)),
              [View]() { return Quad()->GetView() == View; });
    }

    // R puts a flying quad back on the pad, disarmed.
    ArmOnThePad(Run);
    Await(Run, TEXT("the quad takes off"), [Run]() {
        HoldAltitude(*Run->Sticks, 2.0F);
        return -Snapshot().quad.position_m.z > 1.0F;
    });
    PressKey(Run, EKeys::R);
    Await(Run, TEXT("R puts it back on the pad"), []() {
        const sim::SimSnapshot& S = Snapshot();
        return S.quad.on_ground && Cm(S.quad.position_m).IsNearlyZero(1.0) &&
               S.controller.arm_state == fc::ArmState::Disarmed;
    });
    Do(Run, [this, Run]() {
        TestTrue(TEXT("R starts the simulated time again"), Snapshot().time_us < 1'000'000);
        Run->Sticks->Throttle = 0.0F;
    });
    EndGame(Run);
    return true;
}

// --- The overlay
// ----------------------------------------------------------------------------------

namespace DroneSimFirstFlightTest {

// No radio at all, as when it's unplugged.
class FNoRadio final : public FRadioSource {
public:
    FRadioReading Read() override {
        return FRadioReading{};
    }
};

// The overlay's lines down the left, joined, so a failure shows them all.
FString OverlayLines() {
    const ADroneSimHud* Overlay = Hud();
    return Overlay != nullptr ? FString::Join(Overlay->StatusLines(), TEXT(" | "))
                              : FString(TEXT("(no overlay)"));
}

} // namespace DroneSimFirstFlightTest

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FOverlayTest, "DroneSim.FirstFlight.Overlay",
                                 EAutomationTestFlags::EditorContext |
                                     EAutomationTestFlags::ProductFilter)

bool FOverlayTest::RunTest(const FString& Parameters) {
    const FRunRef Run = StartGame(this);

    // On the pad, ARM off: armed or not, what stops it arming, the mode, and nothing more.
    Await(Run, TEXT("the gyro calibrates"), []() { return Snapshot().controller.calibrated; });
    AwaitFrames(Run, 2);
    Do(Run, [this]() {
        TestEqual(TEXT("On the pad, ARM off"), OverlayLines(),
                  FString(TEXT("disarmed | ARM on, throttle down, to arm | angle mode")));
    });

    // With no radio, it says so once: not again as what stops it arming.
    Do(Run, []() { Simulation()->SetRadioSource(MakeUnique<FNoRadio>()); });
    AwaitFrames(Run, 3);
    Do(Run, [this, Run]() {
        TestEqual(TEXT("With no radio"), OverlayLines(),
                  FString(TEXT("no radio: plug the Boxer in over USB, or pair it over Bluetooth "
                               "(ExpressLRS BLE Joystick) | disarmed | angle mode")));
        Simulation()->SetRadioSource(MakeUnique<FScriptedRadio>(Run->Sticks));
    });
    // The link is back: the controller must see ARM off before it arms again.
    AwaitFrames(Run, 2);

    // Armed.
    ArmOnThePad(Run);
    AwaitFrames(Run, 2);
    Do(Run,
       [this]() { TestEqual(TEXT("Armed"), OverlayLines(), FString(TEXT("armed | angle mode"))); });

    // Climb, switch ARM off, and the quad falls: it meets the ground at 11 m/s, which would have
    // crashed a real quad. Nothing on the screen says so: it bounces, comes to rest, and the
    // overlay is as it was on the pad.
    Await(Run, TEXT("the quad climbs to 6 m"), [Run]() {
        HoldAltitude(*Run->Sticks, 6.5F);
        return -Snapshot().quad.position_m.z > 6.0F;
    });
    Do(Run, [Run]() { Run->Sticks->bArm = false; });
    TSharedRef<bool> bHitHard = MakeShared<bool>(false);
    Await(Run, TEXT("the quad falls, bounces and comes to rest"), [bHitHard]() {
        *bHitHard = *bHitHard || Snapshot().events.hard_hit.has_value();
        return Snapshot().quad.on_ground;
    });
    AwaitFrames(Run, 2);
    Do(Run, [this, Run, bHitHard]() {
        TestTrue(TEXT("Dropped from 6 m, the quad hit the ground hard"), *bHitHard);
        TestEqual(TEXT("Back on the ground, ARM off"), OverlayLines(),
                  FString(TEXT("disarmed | ARM on, throttle down, to arm | angle mode")));
        Run->Sticks->Throttle = 0.0F;
        Simulation()->Reset();
    });
    EndGame(Run);
    return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS && WITH_EDITOR
