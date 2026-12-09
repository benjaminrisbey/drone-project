#include "DroneSimSubsystem.h"

#include "DroneSim.h"
#include "Engine/Level.h"
#include "Engine/World.h"

namespace {

// How long the note that the quad left the map, and was put back on the pad, stays up.
constexpr float kLeftMapNoteS = 3.0F;

} // namespace

void FDroneSimTickFunction::ExecuteTick(float DeltaTime, ELevelTick TickType,
                                        ENamedThreads::Type CurrentThread,
                                        const FGraphEventRef& MyCompletionGraphEvent) {
    if (Subsystem != nullptr && TickType != LEVELTICK_ViewportsOnly) {
        Subsystem->Step(DeltaTime);
    }
}

FString FDroneSimTickFunction::DiagnosticMessage() {
    return TEXT("UDroneSimSubsystem: the simulation's steps");
}

FName FDroneSimTickFunction::DiagnosticContext(bool bDetailed) {
    return FName(TEXT("DroneSimSubsystem"));
}

bool UDroneSimSubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const {
    return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

void UDroneSimSubsystem::Initialize(FSubsystemCollectionBase& Collection) {
    Super::Initialize(Collection);
    Simulation = MakeUnique<FDroneSimulation>();
    Snapshot = Simulation->Snapshot();
    RadioSource = MakeJoystickRadioSource();
}

void UDroneSimSubsystem::OnWorldBeginPlay(UWorld& InWorld) {
    Super::OnWorldBeginPlay(InWorld);
    TickFunction.Subsystem = this;
    TickFunction.bCanEverTick = true;
    TickFunction.bStartWithTickEnabled = true;
    TickFunction.TickGroup = TG_PrePhysics;
    TickFunction.EndTickGroup = TG_PrePhysics;
    TickFunction.RegisterTickFunction(InWorld.PersistentLevel);
}

void UDroneSimSubsystem::Deinitialize() {
    if (TickFunction.IsTickFunctionRegistered()) {
        TickFunction.UnRegisterTickFunction();
    }
    TickFunction.Subsystem = nullptr;
    RadioSource.Reset();
    Simulation.Reset();
    Super::Deinitialize();
}

void UDroneSimSubsystem::Step(float DeltaTime) {
    Radio = RadioSource != nullptr ? RadioSource->Read() : FRadioReading{};
    fc::RcInput Sticks = Radio.bConnected
                             ? FDroneSimulation::SticksFromAxes(Radio.Axes, Radio.Layout)
                             : fc::RcInput{};
    Sticks.link_ok = Radio.bConnected; // no radio counts as no link

    Snapshot = Simulation->Advance(DeltaTime, Sticks, Commands);
    Commands = sim::SimCommands{};
    ++Frames;

    LeftMapNoteS = FMath::Max(LeftMapNoteS - DeltaTime, 0.0F);
    if (Snapshot.events.left_map) {
        LeftMapNoteS = kLeftMapNoteS;
    }
}

void UDroneSimSubsystem::SetLevelCollision(const sim::Surfaces& Surfaces, const sim::Bounds& Edges,
                                           float GroundZM) {
    Simulation->SetLevelCollision(Surfaces, Edges, GroundZM);
}

void UDroneSimSubsystem::ClearMap() {
    if (Simulation != nullptr) {
        Simulation->ClearMap();
    }
}

void UDroneSimSubsystem::SetRadioSource(TUniquePtr<FRadioSource> Source) {
    RadioSource = MoveTemp(Source);
}
