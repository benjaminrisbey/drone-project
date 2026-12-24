#include "proto/blackbox.hpp"

namespace proto {

namespace {

// Betaflight's predictor and encoding numbers (blackbox_fielddefs.h).
enum class Predictor : std::uint8_t { None = 0, Previous = 1, StraightLine = 2, Increment = 6 };
enum class Encoding : std::uint8_t { SignedVb = 0, UnsignedVb = 1, Null = 9 };

struct Field {
    std::string_view name;
    bool is_signed{};
    Predictor p_predictor{};
    Encoding p_encoding{};
};

// A field that is signed, and in a P frame the change from the last frame.
constexpr Field changes(std::string_view name) {
    return {.name = name,
            .is_signed = true,
            .p_predictor = Predictor::Previous,
            .p_encoding = Encoding::SignedVb};
}

// The same, unsigned.
constexpr Field unsigned_changes(std::string_view name) {
    return {.name = name,
            .is_signed = false,
            .p_predictor = Predictor::Previous,
            .p_encoding = Encoding::SignedVb};
}

// The main frame's fields, as BlackboxMain lists them. In an I frame every field is written
// whole, signed or unsigned as it is; in a P frame as the change from its prediction.
constexpr std::array<Field, BlackboxEncoder::kMainFields> kMain{{
    {.name = "loopIteration",
     .is_signed = false,
     .p_predictor = Predictor::Increment,
     .p_encoding = Encoding::Null},
    {.name = "time",
     .is_signed = false,
     .p_predictor = Predictor::StraightLine,
     .p_encoding = Encoding::SignedVb},
    changes("axisP[0]"),
    changes("axisP[1]"),
    changes("axisP[2]"),
    changes("axisI[0]"),
    changes("axisI[1]"),
    changes("axisI[2]"),
    changes("axisD[0]"),
    changes("axisD[1]"),
    changes("axisD[2]"),
    changes("axisF[0]"),
    changes("axisF[1]"),
    changes("axisF[2]"),
    changes("rcCommand[0]"),
    changes("rcCommand[1]"),
    changes("rcCommand[2]"),
    unsigned_changes("rcCommand[3]"),
    changes("setpoint[0]"),
    changes("setpoint[1]"),
    changes("setpoint[2]"),
    changes("setpoint[3]"),
    unsigned_changes("vbatLatest"),
    changes("gyroADC[0]"),
    changes("gyroADC[1]"),
    changes("gyroADC[2]"),
    changes("gyroUnfilt[0]"),
    changes("gyroUnfilt[1]"),
    changes("gyroUnfilt[2]"),
    changes("accSmooth[0]"),
    changes("accSmooth[1]"),
    changes("accSmooth[2]"),
    unsigned_changes("motor[0]"),
    unsigned_changes("motor[1]"),
    unsigned_changes("motor[2]"),
    unsigned_changes("motor[3]"),
}};

// The slow frame's fields, all unsigned and written whole.
constexpr std::array<std::string_view, 5> kSlow{"flightModeFlags", "stateFlags", "failsafePhase",
                                                "rxSignalReceived", "rxFlightChannelsValid"};

constexpr std::uint8_t kEventLoggingResume = 14;
constexpr std::uint8_t kEventDisarm = 15;
constexpr std::uint8_t kEventLogEnd = 255;

// A main frame's fields as plain numbers, in kMain's order, and how many were filled in.
struct Flat {
    std::array<std::int32_t, BlackboxEncoder::kMainFields> values{};
    std::size_t count{};
};

constexpr Flat flatten(const BlackboxMain& m) noexcept {
    Flat flat;
    auto& v = flat.values;
    std::size_t& n = flat.count;
    v[n++] = static_cast<std::int32_t>(m.iteration);
    v[n++] = static_cast<std::int32_t>(m.time_us);
    for (const auto* group : {&m.p, &m.i, &m.d, &m.f}) {
        for (const std::int32_t x : *group) {
            v[n++] = x;
        }
    }
    for (const auto* group : {&m.rc_command, &m.setpoint}) {
        for (const std::int32_t x : *group) {
            v[n++] = x;
        }
    }
    v[n++] = m.vbat_cv;
    for (const auto* group : {&m.gyro, &m.gyro_raw, &m.acc}) {
        for (const std::int32_t x : *group) {
            v[n++] = x;
        }
    }
    for (const std::int32_t x : m.motor) {
        v[n++] = x;
    }
    return flat;
}

// BlackboxMain's fields are exactly the ones kMain names: one more or fewer, in either, and
// this stops the build. (One too many would also write past the array, which a compiler
// refuses while it works flatten() out here.)
static_assert(flatten(BlackboxMain{}).count == BlackboxEncoder::kMainFields,
              "BlackboxMain and kMain must list the same fields");
// The longest number is 5 bytes: 32 bits, 7 to a byte. So the longest frame, a main frame with
// every field at its longest, fits the room every encoder asks for, and Bytes needn't check.
constexpr std::size_t kMostNumberBytes = 5;
static_assert(1 + (BlackboxEncoder::kMainFields * kMostNumberBytes) <= kBlackboxMaxFrame,
              "kBlackboxMaxFrame must hold a main frame of the longest numbers");
static_assert(1 + (kSlow.size() * kMostNumberBytes) <= kBlackboxMaxFrame);

// Bytes into a buffer known to be big enough (each encoder checks for kBlackboxMaxFrame first).
class Bytes {
public:
    explicit Bytes(std::span<std::uint8_t> out) noexcept : out_{out} {}

    void byte(std::uint8_t b) noexcept {
        out_[size_++] = b;
    }
    void unsigned_vb(std::uint32_t value) noexcept {
        while (value > 0x7FU) {
            byte(static_cast<std::uint8_t>((value & 0x7FU) | 0x80U));
            value >>= 7U;
        }
        byte(static_cast<std::uint8_t>(value));
    }
    void signed_vb(std::int32_t value) noexcept {
        // Zig-zag: the sign into the lowest bit.
        const auto u = static_cast<std::uint32_t>(value);
        unsigned_vb((u << 1U) ^ (value < 0 ? 0xFFFFFFFFU : 0U));
    }
    [[nodiscard]] std::size_t size() const noexcept {
        return size_;
    }

private:
    std::span<std::uint8_t> out_;
    std::size_t size_{};
};

// a - b, and 2 a - b, wrapping as the reader's 32-bit fields do.
std::int32_t minus(std::int32_t a, std::int32_t b) noexcept {
    return static_cast<std::int32_t>(static_cast<std::uint32_t>(a) - static_cast<std::uint32_t>(b));
}
std::int32_t straight_line(std::int32_t a, std::int32_t b) noexcept {
    const auto twice = 2U * static_cast<std::uint32_t>(a);
    return static_cast<std::int32_t>(twice - static_cast<std::uint32_t>(b));
}

} // namespace

void BlackboxHeader::text(std::string_view s) noexcept {
    for (const char c : s) {
        if (size_ < out_.size()) {
            out_[size_++] = static_cast<std::uint8_t>(c);
        } else {
            ok_ = false;
        }
    }
}

void BlackboxHeader::number(std::int64_t n) noexcept {
    std::array<char, 24> digits{};
    std::size_t count = 0;
    const bool negative = n < 0;
    auto u = negative ? static_cast<std::uint64_t>(-(n + 1)) + 1U : static_cast<std::uint64_t>(n);
    do {
        digits[count++] = static_cast<char>('0' + (u % 10U));
        u /= 10U;
    } while (u > 0);
    if (negative) {
        text("-");
    }
    while (count > 0) {
        text(std::string_view{&digits[--count], 1});
    }
}

void BlackboxHeader::line(std::string_view name, std::string_view value) noexcept {
    text("H ");
    text(name);
    text(":");
    text(value);
    text("\n");
}

void BlackboxHeader::line(std::string_view name, std::int32_t value) noexcept {
    line(name, {value});
}

void BlackboxHeader::line(std::string_view name,
                          std::initializer_list<std::int32_t> values) noexcept {
    text("H ");
    text(name);
    text(":");
    bool first = true;
    for (const std::int32_t v : values) {
        if (!first) {
            text(",");
        }
        number(v);
        first = false;
    }
    text("\n");
}

void BlackboxHeader::line_hex(std::string_view name, std::uint32_t value) noexcept {
    constexpr std::string_view kHex = "0123456789abcdef";
    std::array<char, 10> s{'0', 'x'};
    for (std::size_t i = 0; i < 8; ++i) {
        s[2 + i] = kHex[(value >> (28U - (4U * i))) & 0xFU];
    }
    line(name, std::string_view{s.data(), s.size()});
}

void BlackboxHeader::start(std::uint32_t steps_a_frame) noexcept {
    line("Product", "Blackbox flight data recorder by Nicholas Sherlock");
    line("Data version", 2);
    // Both count control steps, as Betaflight's do: an I frame every kBlackboxIInterval frames
    // is one every that many times steps_a_frame steps, and of the steps between, one in
    // steps_a_frame has a frame.
    const std::uint32_t every = steps_a_frame == 0 ? 1 : steps_a_frame;
    line("I interval", static_cast<std::int32_t>(kBlackboxIInterval * every));
    text("H P interval:1/");
    number(every);
    text("\n");

    // The main fields: names, then signedness, then each frame's predictors and encodings.
    const auto each = [this](std::string_view name, auto value_of) {
        text("H Field ");
        text(name);
        text(":");
        for (std::size_t i = 0; i < kMain.size(); ++i) {
            if (i > 0) {
                text(",");
            }
            value_of(kMain[i]);
        }
        text("\n");
    };
    each("I name", [this](const Field& f) { text(f.name); });
    each("I signed", [this](const Field& f) { number(f.is_signed ? 1 : 0); });
    each("I predictor",
         [this](const Field&) { number(static_cast<std::uint8_t>(Predictor::None)); });
    each("I encoding", [this](const Field& f) {
        number(static_cast<std::uint8_t>(f.is_signed ? Encoding::SignedVb : Encoding::UnsignedVb));
    });
    each("P predictor",
         [this](const Field& f) { number(static_cast<std::uint8_t>(f.p_predictor)); });
    each("P encoding", [this](const Field& f) { number(static_cast<std::uint8_t>(f.p_encoding)); });

    const auto slow = [this](std::string_view name, auto value_of) {
        text("H Field S ");
        text(name);
        text(":");
        for (std::size_t i = 0; i < kSlow.size(); ++i) {
            if (i > 0) {
                text(",");
            }
            value_of(kSlow[i]);
        }
        text("\n");
    };
    slow("name", [this](std::string_view n) { text(n); });
    slow("signed", [this](std::string_view) { number(0); });
    slow("predictor",
         [this](std::string_view) { number(static_cast<std::uint8_t>(Predictor::None)); });
    slow("encoding",
         [this](std::string_view) { number(static_cast<std::uint8_t>(Encoding::UnsignedVb)); });
}

void BlackboxEncoder::reset() noexcept {
    count_ = 0;
}

std::size_t BlackboxEncoder::main(const BlackboxMain& frame, std::span<std::uint8_t> out) noexcept {
    if (out.size() < kBlackboxMaxFrame) {
        return 0;
    }
    const auto values = flatten(frame).values;
    Bytes b{out};
    if (count_ % kBlackboxIInterval == 0) {
        b.byte('I');
        for (std::size_t i = 0; i < kMainFields; ++i) {
            if (kMain[i].is_signed) {
                b.signed_vb(values[i]);
            } else {
                b.unsigned_vb(static_cast<std::uint32_t>(values[i]));
            }
        }
        previous2_ = values; // as the reader keeps them after an I frame: both the same
    } else {
        b.byte('P');
        for (std::size_t i = 0; i < kMainFields; ++i) {
            const Field& f = kMain[i];
            std::int32_t predicted = 0;
            switch (f.p_predictor) {
            case Predictor::Previous:
                predicted = previous_[i];
                break;
            case Predictor::StraightLine:
                predicted = straight_line(previous_[i], previous2_[i]);
                break;
            case Predictor::Increment:
            case Predictor::None:
                break;
            }
            if (f.p_encoding != Encoding::Null) {
                b.signed_vb(minus(values[i], predicted));
            }
        }
        previous2_ = previous_;
    }
    previous_ = values;
    ++count_;
    return b.size();
}

std::size_t BlackboxEncoder::slow(const BlackboxSlow& frame, std::span<std::uint8_t> out) noexcept {
    if (out.size() < kBlackboxMaxFrame) {
        return 0;
    }
    Bytes b{out};
    b.byte('S');
    b.unsigned_vb(frame.flight_mode_flags);
    b.unsigned_vb(frame.state_flags);
    b.unsigned_vb(frame.failsafe_phase);
    b.unsigned_vb(frame.rx_signal_received ? 1U : 0U);
    b.unsigned_vb(frame.rx_flight_channels_valid ? 1U : 0U);
    return b.size();
}

std::size_t BlackboxEncoder::resume_event(std::uint32_t iteration, std::uint32_t time_us,
                                          std::span<std::uint8_t> out) noexcept {
    if (out.size() < kBlackboxMaxFrame) {
        return 0;
    }
    Bytes b{out};
    b.byte('E');
    b.byte(kEventLoggingResume);
    b.unsigned_vb(iteration);
    b.unsigned_vb(time_us);
    return b.size();
}

std::size_t BlackboxEncoder::disarm_event(std::uint32_t reason,
                                          std::span<std::uint8_t> out) noexcept {
    if (out.size() < kBlackboxMaxFrame) {
        return 0;
    }
    Bytes b{out};
    b.byte('E');
    b.byte(kEventDisarm);
    b.unsigned_vb(reason);
    return b.size();
}

std::size_t BlackboxEncoder::end_event(std::span<std::uint8_t> out) noexcept {
    if (out.size() < kBlackboxMaxFrame) {
        return 0;
    }
    Bytes b{out};
    b.byte('E');
    b.byte(kEventLogEnd);
    for (const char c : std::string_view{"End of log"}) {
        b.byte(static_cast<std::uint8_t>(c));
    }
    b.byte(0);
    return b.size();
}

} // namespace proto
