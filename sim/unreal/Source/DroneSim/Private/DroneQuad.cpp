#include "DroneQuad.h"

#include "Camera/CameraComponent.h"
#include "Components/SceneComponent.h"
#include "Components/StaticMeshComponent.h"
#include "DroneSim.h"
#include "DroneSimSettings.h"
#include "DroneSimSubsystem.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"

THIRD_PARTY_INCLUDES_START
#include "sim/unreal_frames.hpp"

#include <fc/math.hpp>
#include <fc/quad_layout.hpp>
#include <fc/quaternion.hpp>
#include <fc/types.hpp>
THIRD_PARTY_INCLUDES_END

#include <cmath>
#include <cstddef>

namespace {

constexpr int32 kMotors = 4;

// Where the cameras and the model sit: metres, in the physics' frames (North-East-Down in the
// world, Forward-Right-Down on the quad).
constexpr float kChaseBackM = 2.5F;
constexpr float kChaseUpM = 0.9F;
constexpr fc::Vec3 kFpvLensM{.x = 0.06F, .y = 0.0F, .z = -0.02F}; // on the quad, from its centre
// The model stands on short legs: its origin is 3 cm above the centre the physics moves, and each
// prop's hub 3 mm below that origin.
constexpr fc::Vec3 kLegsM{.x = 0.0F, .y = 0.0F, .z = -0.03F};
constexpr float kPropHubBelowOriginM = 0.003F;

// The fields of view are vertical. Unreal's camera takes a horizontal one, at its aspect ratio
// (16:9); told to keep the vertical one (AspectRatio_MaintainYFOV), it shows the same picture at
// any window shape.
constexpr float kChaseFovDeg = 60.0F;
constexpr float kFpvFovDeg = 80.0F;
constexpr float kCameraAspect = 16.0F / 9.0F;

float HorizontalFovDeg(float VerticalDeg) {
    const float HalfRad = FMath::DegreesToRadians(VerticalDeg) / 2.0F;
    return FMath::RadiansToDegrees(2.0F * FMath::Atan(FMath::Tan(HalfRad) * kCameraAspect));
}

FVector ToUnreal(fc::Vec3 V) {
    const sim::UnrealVector U = sim::to_unreal(V);
    return FVector(U.x, U.y, U.z);
}

FQuat ToUnreal(fc::Quat Q) {
    const sim::UnrealQuat U = sim::to_unreal(Q);
    return FQuat(U.x, U.y, U.z, U.w);
}

// A camera at Eye, looking at Target, level (world up as its up).
FRotator LookingAt(fc::Vec3 Eye, fc::Vec3 Target) {
    return (ToUnreal(Target) - ToUnreal(Eye)).Rotation();
}

const UDroneSimSubsystem* SubsystemOf(const UWorld* World) {
    return World != nullptr ? World->GetSubsystem<UDroneSimSubsystem>() : nullptr;
}

} // namespace

ADroneQuad::ADroneQuad() {
    PrimaryActorTick.bCanEverTick = true;
    PrimaryActorTick.TickGroup = TG_PostPhysics;
    SetActorEnableCollision(false);

    Centre = CreateDefaultSubobject<USceneComponent>(TEXT("Centre"));
    RootComponent = Centre;

    Body = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("Body"));
    Body->SetupAttachment(Centre);
    Body->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Body->SetRelativeLocation(ToUnreal(kLegsM));
    BodyModel = TSoftObjectPtr<UStaticMesh>(FSoftObjectPath(TEXT("/Game/Quad/SM_Quad.SM_Quad")));

    for (int32 Motor = 0; Motor < kMotors; ++Motor) {
        UStaticMeshComponent* Prop = CreateDefaultSubobject<UStaticMeshComponent>(
            *FString::Printf(TEXT("Prop%d"), Motor + 1));
        Prop->SetupAttachment(Centre);
        Prop->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Props.Add(Prop);
        PropModels.Add(TSoftObjectPtr<UStaticMesh>(FSoftObjectPath(
            FString::Printf(TEXT("/Game/Quad/Prop_%03d.Prop_%03d"), Motor + 1, Motor + 1))));
    }
    PropAnglesDeg.Init(0.0F, kMotors);

    Camera = CreateDefaultSubobject<UCameraComponent>(TEXT("Camera"));
    Camera->SetupAttachment(Centre);
    // Placed in the world each frame, for whichever view is on.
    Camera->SetUsingAbsoluteLocation(true);
    Camera->SetUsingAbsoluteRotation(true);
    Camera->SetUsingAbsoluteScale(true);
    Camera->bConstrainAspectRatio = false;
    Camera->bOverrideAspectRatioAxisConstraint = true;
    Camera->AspectRatioAxisConstraint = AspectRatio_MaintainYFOV;
    Camera->SetAspectRatio(kCameraAspect);
}

void ADroneQuad::BeginPlay() {
    Super::BeginPlay();
    if (UStaticMesh* Mesh = BodyModel.LoadSynchronous()) {
        Body->SetStaticMesh(Mesh);
    } else {
        UE_LOG(LogDroneSim, Warning, TEXT("No model of the quad at %s."), *BodyModel.ToString());
    }
    for (int32 Motor = 0; Motor < kMotors && Motor < PropModels.Num(); ++Motor) {
        if (UStaticMesh* Mesh = PropModels[Motor].LoadSynchronous()) {
            Props[Motor]->SetStaticMesh(Mesh);
        }
    }
    ShowSnapshot();
    AimCamera();
}

void ADroneQuad::Tick(float DeltaSeconds) {
    Super::Tick(DeltaSeconds);
    ShowSnapshot();
    AimCamera();
}

void ADroneQuad::NextView() {
    switch (View) {
    case EDroneView::Chase:
        View = EDroneView::Fpv;
        break;
    case EDroneView::Fpv:
        View = EDroneView::Chase;
        break;
    }
    AimCamera();
}

float ADroneQuad::GetPropAngleDeg(int32 Motor) const {
    return PropAnglesDeg.IsValidIndex(Motor) ? PropAnglesDeg[Motor] : 0.0F;
}

void ADroneQuad::ShowSnapshot() {
    const UDroneSimSubsystem* Sim = SubsystemOf(GetWorld());
    if (Sim == nullptr) {
        return;
    }
    const sim::SimSnapshot& Snapshot = Sim->GetSnapshot();
    SetActorLocationAndRotation(ToUnreal(Snapshot.quad.position_m),
                                ToUnreal(Snapshot.quad.attitude));

    // Each prop turns at its rotor's speed through the simulated time since the last snapshot
    // shown, so it stands still while paused. (At full speed, about 460 turns a second, it turns
    // several times a frame: a camera sees it as a real one would.)
    const sim::QuadParams& Params = Sim->GetSimulation().QuadParams();
    const double SimSeconds = Snapshot.time_us >= ShownTimeUs
                                  ? static_cast<double>(Snapshot.time_us - ShownTimeUs) * 1e-6
                                  : 0.0; // a reset starts the clock again
    ShownTimeUs = Snapshot.time_us;
    constexpr double kDegPerSecondPerRpm = 360.0 / 60.0;
    for (int32 Motor = 0; Motor < kMotors; ++Motor) {
        const auto Index = static_cast<std::size_t>(Motor);
        const double DegPerS = static_cast<double>(Snapshot.rotor_speeds[Index]) *
                               static_cast<double>(Params.full_rotor_speed_rpm) *
                               kDegPerSecondPerRpm;
        const double Turned = static_cast<double>(fc::kQuadX[Index].spin) * DegPerS * SimSeconds;
        PropAnglesDeg[Motor] = static_cast<float>(
            FMath::Fmod(FMath::Fmod(PropAnglesDeg[Motor] + Turned, 360.0) + 360.0, 360.0));
        const fc::Vec3 Hub = Sim->GetSimulation().MotorPositionM(Motor) + kLegsM +
                             fc::Vec3{.x = 0.0F, .y = 0.0F, .z = kPropHubBelowOriginM};
        // Clockwise seen from above is a positive yaw in Unreal, as in our frames.
        Props[Motor]->SetRelativeLocationAndRotation(ToUnreal(Hub),
                                                     FRotator(0.0, PropAnglesDeg[Motor], 0.0));
    }
}

void ADroneQuad::AimCamera() {
    const UDroneSimSubsystem* Sim = SubsystemOf(GetWorld());
    if (Sim == nullptr) {
        return;
    }
    const sim::QuadState& Quad = Sim->GetSnapshot().quad;
    const bool bFpv = View == EDroneView::Fpv;
    // In FPV the camera is inside the model, so the quad is hidden there.
    Body->SetHiddenInGame(bFpv);
    for (UStaticMeshComponent* Prop : Props) {
        Prop->SetHiddenInGame(bFpv);
    }

    switch (View) {
    case EDroneView::Chase: {
        const float Yaw = fc::to_euler(Quad.attitude).yaw_rad;
        const fc::Vec3 Eye = Quad.position_m + fc::Vec3{.x = -std::cos(Yaw) * kChaseBackM,
                                                        .y = -std::sin(Yaw) * kChaseBackM,
                                                        .z = -kChaseUpM};
        Camera->SetWorldLocationAndRotation(ToUnreal(Eye), LookingAt(Eye, Quad.position_m));
        Camera->SetFieldOfView(HorizontalFovDeg(kChaseFovDeg));
        break;
    }
    case EDroneView::Fpv: {
        const float TiltRad = fc::deg_to_rad(GetDefault<UDroneSimSettings>()->FpvCameraTiltDeg);
        const fc::Quat Lens =
            Quad.attitude *
            fc::from_euler({.roll_rad = 0.0F, .pitch_rad = TiltRad, .yaw_rad = 0.0F});
        const fc::Vec3 Eye = Quad.position_m + fc::rotate(Quad.attitude, kFpvLensM);
        Camera->SetWorldLocationAndRotation(ToUnreal(Eye), ToUnreal(Lens));
        Camera->SetFieldOfView(HorizontalFovDeg(kFpvFovDeg));
        break;
    }
    }
}
