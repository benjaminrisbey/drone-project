// Keeps watch on the microSD card while the quad is disarmed: notices one that has stopped
// answering, and starts it again, or a card put in since, a step at a time.
//
// A card stops answering when it is pulled out, or when its supply dips for a moment and it
// starts over by itself, forgetting the address it was given: from then it says nothing to the
// commands a started card takes. Nothing but starting it again brings it back. And a card that
// wasn't in at start-up is started the same way once it is.
//
// So, once a second, the card is asked its state. One that doesn't answer, twice, is lost:
// the caller drops what it knew of the card's volume. Then the card's start-up is begun, at
// once and every two seconds after that for as long as it fails, and moved on a command each
// poll(), so the loop never waits for a card to start. When it has, the caller finds the
// volume again.
//
// Only poll() it while nothing else is using the card, and the quad is disarmed: its steps
// wait for a command's answer each, half a millisecond at the speed a card starts at.
#pragma once

#include <cstdint>

namespace fw {

// What the watch needs of the card's driver.
class WatchedCard {
public:
    enum class Start : std::uint8_t { Working, Ready, Failed };

    // Whether the card answers as one that is started and ready does.
    virtual bool answers() = 0;
    // Begins starting the card from nothing, and moves that on by one step.
    virtual void begin_start() = 0;
    virtual Start step_start() = 0;

protected:
    ~WatchedCard() = default;
};

class CardWatch {
public:
    enum class Event : std::uint8_t {
        None,
        Lost,  // the card has stopped answering: what was known of it is no longer true
        Found, // a card has been started: it is ready to be read
    };

    static constexpr std::uint32_t kAskEveryMs = 1000;
    static constexpr std::uint32_t kStartEveryMs = 2000;

    // From here: `present` is whether the card was started at start-up.
    void reset(bool present, std::uint32_t now_ms) noexcept;

    // Call it each time round the loop, while disarmed and with nothing else using the card.
    [[nodiscard]] Event poll(WatchedCard& card, std::uint32_t now_ms) noexcept;

    [[nodiscard]] bool present() const noexcept {
        return state_ == State::Present;
    }
    // How many times a card has been started since reset(): each was a Found.
    [[nodiscard]] std::uint32_t starts() const noexcept {
        return starts_;
    }

private:
    enum class State : std::uint8_t { Present, Absent, Starting };

    State state_{State::Absent};
    std::uint32_t since_ms_{}; // when it was last asked, or its start-up last failed
    bool start_now_{};         // just lost: don't wait kStartEveryMs for the first try
    std::uint32_t starts_{};
};

} // namespace fw
