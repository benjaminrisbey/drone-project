#pragma once

// The link to the flight controller: all a step needs from it. The IMU sample and the sticks go
// in; the motor commands and the controller's state come out. Today the controller is compiled
// into the simulator (InProcessLink). Behind the same link it could later be our firmware on a
// board, over a cable, with the physics unchanged.

#include <fc/flight_controller.hpp>
#include <fc/types.hpp>

namespace sim {

class FcLink {
public:
    FcLink() = default;
    virtual ~FcLink() = default;
    FcLink(const FcLink&) = delete;
    FcLink& operator=(const FcLink&) = delete;
    FcLink(FcLink&&) = delete;
    FcLink& operator=(FcLink&&) = delete;

    // One step of the controller, dt seconds after the last: four motor commands, each 0 .. 1, in
    // motor order.
    virtual fc::MotorOutputs update(const fc::ImuSample& imu, const fc::RcInput& rc, float dt) = 0;

    // What the controller saw and decided in its last step.
    [[nodiscard]] virtual const fc::State& state() const = 0;

    [[nodiscard]] virtual const fc::Config& config() const = 0;

    // New settings, in flight, as FlightController::set_config takes them.
    virtual void set_config(const fc::Config& cfg) = 0;
};

// The controller compiled into the simulator, called directly. It flies the SimState's controller
// rather than owning one, so `state = SimState{}` powers the controller up afresh.
class InProcessLink final : public FcLink {
public:
    explicit InProcessLink(fc::FlightController& controller) noexcept;

    fc::MotorOutputs update(const fc::ImuSample& imu, const fc::RcInput& rc, float dt) override;
    [[nodiscard]] const fc::State& state() const override;
    [[nodiscard]] const fc::Config& config() const override;
    void set_config(const fc::Config& cfg) override;

private:
    fc::FlightController& controller_;
};

} // namespace sim
