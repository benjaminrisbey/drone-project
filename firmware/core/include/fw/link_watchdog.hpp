// Decides whether the radio link is up: it is while good RC frames keep arriving, and goes down
// when none has arrived for the timeout (250 ms, the roadmap's A2.6). With the radio switched off
// an ELRS receiver simply stops sending channels, so silence is what loss looks like.
#pragma once

#include <cstdint>

namespace fw {

class LinkWatchdog {
public:
    explicit LinkWatchdog(std::uint32_t timeout_ms = 250) noexcept : timeout_ms_{timeout_ms} {}

    // A good RC frame arrived at `now_ms`.
    void frame(std::uint32_t now_ms) noexcept {
        last_ms_ = now_ms;
        seen_ = true;
    }

    // True if a frame arrived within the timeout. Right across the millisecond counter's wrap.
    [[nodiscard]] bool link_ok(std::uint32_t now_ms) const noexcept {
        return seen_ && (now_ms - last_ms_) < timeout_ms_;
    }

private:
    std::uint32_t timeout_ms_;
    std::uint32_t last_ms_{};
    bool seen_{};
};

} // namespace fw
