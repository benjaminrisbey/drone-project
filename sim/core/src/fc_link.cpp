#include "sim/fc_link.hpp"

namespace sim {

InProcessLink::InProcessLink(fc::FlightController& controller) noexcept : controller_(controller) {}

fc::MotorOutputs InProcessLink::update(const fc::ImuSample& imu, const fc::RcInput& rc, float dt) {
    return controller_.update(imu, rc, dt);
}

const fc::State& InProcessLink::state() const {
    return controller_.state();
}

const fc::Config& InProcessLink::config() const {
    return controller_.config();
}

void InProcessLink::set_config(const fc::Config& cfg) {
    controller_.set_config(cfg);
}

} // namespace sim
