// Tests for the watch kept on the microSD card (fw/card_watch.hpp).

#include <fw/card_watch.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cstdint>

namespace {

using Event = fw::CardWatch::Event;

// A card that answers or doesn't, and starts after `steps_to_start` steps or fails.
struct Card final : fw::WatchedCard {
    bool answering{true};
    int answers_to_spoil{}; // this many of the next askings get no answer all the same
    bool startable{true};
    int steps_to_start{5};

    int asked{};
    int begun{};
    int stepped{};
    int steps_left{};

    bool answers() override {
        ++asked;
        if (answers_to_spoil > 0) {
            --answers_to_spoil;
            return false;
        }
        return answering;
    }
    void begin_start() override {
        ++begun;
        steps_left = steps_to_start;
    }
    Start step_start() override {
        ++stepped;
        if (--steps_left > 0) {
            return Start::Working;
        }
        if (startable) {
            answering = true;
        }
        return startable ? Start::Ready : Start::Failed;
    }
};

// Polls once a millisecond from `from` for `ms`, and returns the time after. Counts the events.
struct Run {
    fw::CardWatch& watch;
    Card& card;
    int lost{};
    int found{};
    std::uint32_t found_at{};

    std::uint32_t operator()(std::uint32_t from, std::uint32_t ms) {
        for (std::uint32_t now = from; now != from + ms; ++now) {
            switch (watch.poll(card, now)) {
            case Event::Lost:
                ++lost;
                break;
            case Event::Found:
                ++found;
                found_at = now;
                break;
            case Event::None:
                break;
            }
        }
        return from + ms;
    }
};

} // namespace

TEST_CASE("Card watch: a card that answers is asked once a second, and nothing happens") {
    fw::CardWatch watch;
    Card card;
    watch.reset(true, 0);
    Run run{.watch = watch, .card = card};
    run(0, 10'500);
    CHECK(card.asked == 10);
    CHECK(card.begun == 0);
    CHECK(run.lost == 0);
    CHECK(run.found == 0);
    CHECK(watch.present());
    CHECK(watch.starts() == 0);
}

TEST_CASE("Card watch: one answer that doesn't come isn't a lost card") {
    fw::CardWatch watch;
    Card card;
    watch.reset(true, 0);
    card.answers_to_spoil = 1;
    Run run{.watch = watch, .card = card};
    run(0, 1500);
    CHECK(card.asked == 2); // asked again at once
    CHECK(run.lost == 0);
    CHECK(watch.present());
}

TEST_CASE("Card watch: a card that stops answering is lost, started again at once, and found") {
    fw::CardWatch watch;
    Card card;
    watch.reset(true, 0);
    Run run{.watch = watch, .card = card};
    std::uint32_t now = run(0, 2500);
    card.answering = false; // its supply dipped: it answers nothing until it is started again
    now = run(now, 600);    // to 3100: asked at 3000
    CHECK(run.lost == 1);
    CHECK(run.found == 1);
    CHECK(card.begun == 1);
    CHECK(card.stepped == 5);    // a step a poll
    CHECK(run.found_at == 3006); // lost at 3000, begun at 3001, five steps
    CHECK(watch.present());
    CHECK(watch.starts() == 1);

    // And it is watched again from there.
    const int asked = card.asked;
    run(now, 5000);
    CHECK(card.asked == asked + 5);
    CHECK(run.lost == 1);
}

TEST_CASE("Card watch: a card that won't start is tried again every two seconds, for ever") {
    fw::CardWatch watch;
    Card card;
    card.answering = false;
    card.startable = false; // pulled out
    watch.reset(true, 0);
    Run run{.watch = watch, .card = card};
    std::uint32_t now = run(0, 1100); // lost at 1000, and its first start fails by 1006
    CHECK(run.lost == 1);
    CHECK(card.begun == 1);
    CHECK_FALSE(watch.present());
    now = run(now, 20'000);
    CHECK(card.begun == 11); // every 2000 ms from the last failure
    CHECK(run.lost == 1);    // lost once, not each time
    CHECK(run.found == 0);
    CHECK(card.asked == 2); // not asked while it is known to be gone

    card.startable = true; // put back
    run(now, 2100);
    CHECK(run.found == 1);
    CHECK(watch.present());
    CHECK(watch.starts() == 1);
}

TEST_CASE("Card watch: with no card at start-up, one put in later is found") {
    fw::CardWatch watch;
    Card card;
    card.answering = false;
    card.startable = false;
    watch.reset(false, 0);
    Run run{.watch = watch, .card = card};
    std::uint32_t now = run(0, 1500);
    CHECK(card.begun == 0); // the first try waits its two seconds: start-up has just tried
    now = run(now, 3000);
    CHECK(card.begun >= 1);
    CHECK(run.lost == 0); // it was never there to lose
    card.startable = true;
    run(now, 2100);
    CHECK(run.found == 1);
    CHECK(watch.starts() == 1);
}

TEST_CASE("Card watch: a start-up left part-way is carried on when it is polled again") {
    // As when the quad is armed during it: the watch isn't polled until it is disarmed.
    fw::CardWatch watch;
    Card card;
    card.answering = false;
    card.steps_to_start = 50;
    watch.reset(true, 0);
    Run run{.watch = watch, .card = card};
    run(0, 1020); // lost at 1000, begun, and some steps in
    CHECK(card.begun == 1);
    CHECK(run.found == 0);
    run(60'000, 100); // a minute later
    CHECK(card.begun == 1);
    CHECK(run.found == 1);
}

TEST_CASE("Card watch: the millisecond count going round doesn't lose a card or a try") {
    fw::CardWatch watch;
    Card card;
    const std::uint32_t start = 0xFFFFFFFFU - 1500U;
    watch.reset(true, start);
    Run run{.watch = watch, .card = card};
    run(start, 3200); // across the wrap
    CHECK(card.asked == 3);
    CHECK(run.lost == 0);
}
