// The Nucleo can't measure a battery: it is powered over USB, and nothing is wired to a pin of
// its converter. So its voltage is always 0, which the live data takes as "not measured".

#include "hal/battery.hpp"

namespace hal {

bool Battery::init() noexcept {
    return false;
}

void Battery::poll(std::uint32_t /*now_ms*/) noexcept {}

std::uint16_t Battery::millivolts() const noexcept {
    return 0;
}

} // namespace hal
