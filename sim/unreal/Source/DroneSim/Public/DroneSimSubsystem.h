#pragma once

// The step loop: every frame, before physics, read the radio, hand the sticks and the keys'
// commands to the simulation, which runs the steps (125 us each) the frame paid for, and keep the
// snapshot it hands back. Everything else in the game reads that snapshot (the quad, the cameras,
// the screen); nothing reaches into the simulation itself.
//
// A world subsystem's own Tick comes after physics, with the other tickable objects, so this one
// ticks through a tick function of its own in TG_PrePhysics instead.

#include "CoreMinimal.h"
#include "DroneSimulation.h"
#include "Engine/EngineBaseTypes.h"
#include "RadioSource.h"
#include "Subsystems/WorldSubsystem.h"
#include "Templates/UniquePtr.h"

#include "DroneSimSubsystem.generated.h"

class UDroneSimSubsystem;

USTRUCT()
struct FDroneSimTickFunction : public FTickFunction {
    GENERATED_BODY()

    UDroneSimSubsystem* Subsystem = nullptr;

    void ExecuteTick(float DeltaTime, ELevelTick TickType, ENamedThreads::Type CurrentThread,
                     const FGraphEventRef& MyCompletionGraphEvent) override;
    FString DiagnosticMessage() override;
    FName DiagnosticContext(bool bDetailed) override;
};

template <>
struct TStructOpsTypeTraits<FDroneSimTickFunction>
    : public TStructOpsTypeTraitsBase2<FDroneSimTickFunction> {
    enum { WithCopy = false };
};

UCLASS()
class DRONESIM_API UDroneSimSubsystem : public UWorldSubsystem {
    GENERATED_BODY()

public:
    // In the game and in Play In Editor; not in the editor's own worlds.
    bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;
    void Initialize(FSubsystemCollectionBase& Collection) override;
    void OnWorldBeginPlay(UWorld& InWorld) override;
    void Deinitialize() override;

    // One frame of DeltaTime seconds: what the tick function runs, before physics.
    void Step(float DeltaTime);

    // The last frame's snapshot: everything there is to draw and show.
    const sim::SimSnapshot& GetSnapshot() const {
        return Snapshot;
    }
    // The radio as it was read for that frame.
    const FRadioReading& GetRadio() const {
        return Radio;
    }
    // The simulation, to read its settings and its map.
    const FDroneSimulation& GetSimulation() const {
        return *Simulation;
    }
    // How many frames have run, and how long until the note that the quad left the map goes.
    int32 GetFrames() const {
        return Frames;
    }
    float GetLeftMapNoteSeconds() const {
        return LeftMapNoteS;
    }

    // Start again, the quad back on the pad, disarmed (R), in the next frame's steps.
    void Reset() {
        Commands.reset = true;
    }
    // Pause, or run on, in the next frame's steps. Only the tests do: the game has no key for it.
    void TogglePause() {
        Commands.toggle_pause = true;
    }

    // The map's surfaces: the level's own collision (FDroneSimulation::SetLevelCollision), or
    // none.
    void SetLevelCollision(const sim::Surfaces& Surfaces, const sim::Bounds& Edges, float GroundZM);
    void ClearMap();

    // Where the sticks come from: the radio as a joystick unless a test hands over its own.
    void SetRadioSource(TUniquePtr<FRadioSource> Source);

private:
    FDroneSimTickFunction TickFunction;
    TUniquePtr<FDroneSimulation> Simulation;
    TUniquePtr<FRadioSource> RadioSource;
    FRadioReading Radio;
    sim::SimSnapshot Snapshot{};
    sim::SimCommands Commands{}; // the keys pressed since the last frame
    int32 Frames = 0;
    float LeftMapNoteS = 0.0F;
};
