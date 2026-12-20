#include "fw/card_watch.hpp"

namespace fw {

void CardWatch::reset(bool present, std::uint32_t now_ms) noexcept {
    state_ = present ? State::Present : State::Absent;
    since_ms_ = now_ms;
    start_now_ = false;
    starts_ = 0;
}

CardWatch::Event CardWatch::poll(WatchedCard& card, std::uint32_t now_ms) noexcept {
    switch (state_) {
    case State::Present:
        if (now_ms - since_ms_ < kAskEveryMs) {
            break;
        }
        since_ms_ = now_ms;
        // Asked twice before it is given up: one answer spoilt on the way isn't a lost card.
        if (card.answers() || card.answers()) {
            break;
        }
        state_ = State::Absent;
        start_now_ = true;
        return Event::Lost;
    case State::Absent:
        if (!start_now_ && now_ms - since_ms_ < kStartEveryMs) {
            break;
        }
        start_now_ = false;
        card.begin_start();
        state_ = State::Starting;
        break;
    case State::Starting:
        switch (card.step_start()) {
        case WatchedCard::Start::Working:
            break;
        case WatchedCard::Start::Ready:
            state_ = State::Present;
            since_ms_ = now_ms;
            ++starts_;
            return Event::Found;
        case WatchedCard::Start::Failed:
            state_ = State::Absent;
            since_ms_ = now_ms;
            break;
        }
        break;
    }
    return Event::None;
}

} // namespace fw
