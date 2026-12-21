#pragma once

// For the closed-loop tests that fly with the motor commands arriving late. The simulator has no
// delay but the rotors' lag; a real quad's loops also wait a few milliseconds for the gyro chip's
// own filter and for the ESC, and gains with no room for that oscillate. Kept apart from
// flight_helpers.hpp, which the Unreal build compiles too.

#include "flight_helpers.hpp"
#include <sim/fc_link.hpp>
#include <sim/quad.hpp>
#include <sim/simulation.hpp>

#include <fc/flight_controller.hpp>
#include <fc/types.hpp>

#include <cmath>
#include <cstddef>
#include <deque>

namespace flight_test {

// The simulation's own controller with its motor commands arriving `late_ms` milliseconds late.
class LateLink final : public sim::FcLink {
public:
    LateLink(fc::FlightController& controller, int late_ms)
        : controller_(controller), waiting_(static_cast<std::size_t>(
                                       std::lround(static_cast<float>(late_ms) * 0.001F / kDt))) {}

    fc::MotorOutputs update(const fc::ImuSample& imu, const fc::RcInput& rc, float dt) override {
        waiting_.push_back(controller_.update(imu, rc, dt));
        const fc::MotorOutputs out = waiting_.front();
        waiting_.pop_front();
        return out;
    }
    [[nodiscard]] const fc::State& state() const override {
        return controller_.state();
    }
    [[nodiscard]] const fc::Config& config() const override {
        return controller_.config();
    }
    void set_config(const fc::Config& cfg) override {
        controller_.set_config(cfg);
    }

private:
    fc::FlightController& controller_;
    std::deque<fc::MotorOutputs> waiting_; // the commands still on their way, oldest first
};

// A quad whose numbers are less kind to the loops than the simulated one's, which are estimates
// from a parts list: its motors are twice as quick, and its frame twice as easy to roll and pitch.
// Both push the roll and pitch loops' gain up and leave less room for delay.
inline sim::QuadParams quick_quad() {
    sim::QuadParams p;
    p.motor_tau_s /= 2.0F;
    p.inertia_kgm2.x /= 2.0F;
    p.inertia_kgm2.y /= 2.0F;
    return p;
}

// A simulation of a quad with `params`, flown through a LateLink.
struct LateFlight {
    LateFlight(const sim::QuadParams& params, int late_ms) : link(s.controller, late_ms) {
        s.quad = sim::Quad(params);
    }
    LateFlight(const LateFlight&) = delete; // the link holds a reference into s
    LateFlight& operator=(const LateFlight&) = delete;

    // Steps the simulation for `seconds` with the same sticks.
    void run(const fc::RcInput& rc, float seconds) {
        const int steps = static_cast<int>(std::lround(seconds / kDt));
        for (int i = 0; i < steps; ++i) {
            step(rc);
        }
    }
    void step(const fc::RcInput& rc) {
        sim::step(s, link, rc, kDt);
    }

    // Arms and puts the quad in a hover, as flight_test::take_off does. Returns the sticks it is
    // left flying on.
    fc::RcInput take_off(fc::Mode mode = fc::Mode::Acro, float altitude_m = 20.0F) {
        fc::RcInput rc = idle(mode);
        run(rc, 1.5F);
        rc.arm_switch = true;
        run(rc, 0.01F);
        sim::QuadState& q = s.quad.state();
        q.position_m.z = -altitude_m;
        q.on_ground = false;
        rc.throttle = hover_throttle(s);
        run(rc, 0.5F);
        return rc;
    }

    sim::SimState s;
    LateLink link;
};

} // namespace flight_test
