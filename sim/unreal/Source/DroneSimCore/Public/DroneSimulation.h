#pragma once

// The simulation as the rest of Unreal sees it: one class, exported from this module, through
// which the game module (DroneSim) runs a sim::SimRunner, gives it a map to hit and reads what it
// did. Our own functions aren't exported from this module (DroneSimCore.Build.cs says why), so
// every call the game module makes into flight_core or sim_core goes through here. Our headers'
// types and inline functions it uses directly: the SimSnapshot it reads, the to_unreal()
// conversions it draws with.
//
// Like a SimRunner, this hands out snapshots and never the SimState, so the steps could move onto
// a thread of their own without the game module changing.

#include "Containers/ArrayView.h"
#include "CoreMinimal.h"
#include "Templates/UniquePtr.h"

THIRD_PARTY_INCLUDES_START
#include "sim/radio.hpp"
#include "sim/sim_runner.hpp"
#include "sim/world.hpp"

#include <fc/arming.hpp>
#include <fc/flight_controller.hpp>
#include <fc/types.hpp>
THIRD_PARTY_INCLUDES_END

#include <optional>

class DRONESIMCORE_API FDroneSimulation {
public:
    FDroneSimulation();
    ~FDroneSimulation();
    FDroneSimulation(const FDroneSimulation&) = delete;
    FDroneSimulation& operator=(const FDroneSimulation&) = delete;
    FDroneSimulation(FDroneSimulation&&) = delete;
    FDroneSimulation& operator=(FDroneSimulation&&) = delete;

    // One frame, FrameTimeS seconds long, as SimRunner::advance: carries out the commands, runs
    // the steps the frame paid for with these sticks (link_ok false with no radio) and returns the
    // snapshot after them.
    sim::SimSnapshot Advance(float FrameTimeS, const fc::RcInput& Sticks,
                             const sim::SimCommands& Commands);

    // The simulation as it is now, covering no steps.
    sim::SimSnapshot Snapshot() const;

    // The map, the level's own collision: Surfaces says what the quad hits there, its floors
    // included (FUnrealSurfaces, in the game module), Edges are the level's edges, and the flat
    // ground lies at GroundZM (world z in metres, down +), below anything the level has. Surfaces
    // must stay until ClearMap.
    void SetLevelCollision(const sim::Surfaces& Surfaces, const sim::Bounds& Edges, float GroundZM);
    // No map: only the flat ground to hit, back at the pad's height, and no edges.
    void ClearMap();
    bool HasMap() const;
    // The map's edges, in metres from the pad. All zero with no map.
    sim::Bounds MapBounds() const;
    // What the quad hits besides the flat ground: the level's own collision. None with no map.
    const sim::Surfaces* MapSurfaces() const;

    // Settings, which a reset keeps.
    const fc::Config& Config() const;
    const sim::QuadParams& QuadParams() const;

    // Where motor `Motor` (0 .. 3, Betaflight's order) sits on the quad, in metres from its
    // centre, Forward-Right-Down.
    fc::Vec3 MotorPositionM(int32 Motor) const;

    // The sticks from a joystick's axes, each -1 .. +1, as Layout says which axis is which
    // (sim::rc_input_from_axes). link_ok is left false: the caller knows whether there's a radio.
    static fc::RcInput SticksFromAxes(TConstArrayView<float> Axes, const sim::AxisLayout& Layout);

    // For tests of what the quad hits: a disarmed quad, its motors off, starting at StartM and
    // moving at VelocityMps (world frame, metres, North-East-Down), run for Seconds of the
    // simulation's steps against Surfaces and the flat ground at GroundZM. It bounces off whatever
    // it hits, however hard. Returns how it ends up. OutHardestHit, if given, gets the hardest hit
    // on the way that would have crashed a real quad (sim::HardHit), or none.
    static sim::QuadState Throw(const sim::Surfaces& Surfaces, fc::Vec3 StartM,
                                fc::Vec3 VelocityMps, float Seconds, float GroundZM = 0.0F,
                                std::optional<sim::HardHit>* OutHardestHit = nullptr);

    // What the controller's states mean, in words (fc::to_string).
    static FString ArmStateText(fc::ArmState ArmState);
    static FString ArmBlockText(fc::ArmBlock Block);

private:
    struct FState;
    TUniquePtr<FState> State;
};
