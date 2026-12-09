// The game module's way into our simulation: DroneSimulation.h says why it's here.

#include "DroneSimulation.h"

THIRD_PARTY_INCLUDES_START
#include "sim/quad.hpp"
#include "sim/simulation.hpp"
THIRD_PARTY_INCLUDES_END

#include <cstddef>
#include <optional>
#include <span>

struct FDroneSimulation::FState {
    sim::SimRunner Runner;
    sim::Bounds Edges{};                          // the map's edges, while HasMap
    const sim::Surfaces* LevelSurfaces = nullptr; // the map: the level's own collision
};

FDroneSimulation::FDroneSimulation() : State(MakeUnique<FState>()) {}

FDroneSimulation::~FDroneSimulation() = default;

sim::SimSnapshot FDroneSimulation::Advance(float FrameTimeS, const fc::RcInput& Sticks,
                                           const sim::SimCommands& Commands) {
    return State->Runner.advance(FrameTimeS, Sticks, Commands);
}

sim::SimSnapshot FDroneSimulation::Snapshot() const {
    return State->Runner.snapshot();
}

void FDroneSimulation::SetLevelCollision(const sim::Surfaces& Surfaces, const sim::Bounds& Edges,
                                         float GroundZM) {
    ClearMap();
    State->LevelSurfaces = &Surfaces;
    State->Edges = Edges;
    State->Runner.set_surfaces(&Surfaces);
    State->Runner.set_bounds(Edges);
    State->Runner.set_ground_z(GroundZM);
}

void FDroneSimulation::ClearMap() {
    State->Runner.set_surfaces(nullptr);
    State->Runner.set_bounds(std::nullopt);
    State->Runner.set_ground_z(0.0F);
    State->Edges = sim::Bounds{};
    State->LevelSurfaces = nullptr;
}

bool FDroneSimulation::HasMap() const {
    return State->LevelSurfaces != nullptr;
}

const sim::Surfaces* FDroneSimulation::MapSurfaces() const {
    return State->LevelSurfaces;
}

sim::Bounds FDroneSimulation::MapBounds() const {
    return State->Edges;
}

const fc::Config& FDroneSimulation::Config() const {
    return State->Runner.config();
}

const sim::QuadParams& FDroneSimulation::QuadParams() const {
    return State->Runner.quad_params();
}

fc::Vec3 FDroneSimulation::MotorPositionM(int32 Motor) const {
    return sim::motor_position_m(State->Runner.quad_params(),
                                 static_cast<std::size_t>(FMath::Clamp(Motor, 0, 3)));
}

sim::QuadState FDroneSimulation::Throw(const sim::Surfaces& Surfaces, fc::Vec3 StartM,
                                       fc::Vec3 VelocityMps, float Seconds, float GroundZM,
                                       std::optional<sim::HardHit>* OutHardestHit) {
    sim::SimState S;
    S.surfaces = &Surfaces;
    S.ground_z_m = GroundZM;
    sim::QuadState& Quad = S.quad.state();
    Quad.position_m = StartM;
    Quad.velocity_mps = VelocityMps;
    Quad.on_ground = false;
    fc::RcInput Sticks; // disarmed, the throttle down
    Sticks.link_ok = true;
    const int32 Steps = FMath::RoundToInt32(Seconds / sim::kStepDt);
    std::optional<sim::HardHit> Hardest;
    for (int32 Step = 0; Step < Steps; ++Step) {
        Hardest = sim::harder(Hardest, sim::step(S, Sticks, sim::kStepDt));
    }
    if (OutHardestHit != nullptr) {
        *OutHardestHit = Hardest;
    }
    return Quad;
}

fc::RcInput FDroneSimulation::SticksFromAxes(TConstArrayView<float> Axes,
                                             const sim::AxisLayout& Layout) {
    return sim::rc_input_from_axes(
        std::span<const float>(Axes.GetData(), static_cast<std::size_t>(Axes.Num())), Layout);
}

FString FDroneSimulation::ArmStateText(fc::ArmState ArmState) {
    return UTF8_TO_TCHAR(fc::to_string(ArmState));
}

FString FDroneSimulation::ArmBlockText(fc::ArmBlock Block) {
    return UTF8_TO_TCHAR(fc::to_string(Block));
}
