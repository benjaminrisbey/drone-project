#include "hud/numbers.hpp"

#include "hud/axes.hpp"
#include "hud/style.hpp"

#include <fc/arming.hpp>
#include <fc/flight_controller.hpp>
#include <fc/math.hpp>
#include <fc/quaternion.hpp>
#include <fc/vec3.hpp>

#include <raylib.h>

#include <array>
#include <cstddef>

namespace sim::hud {

namespace {

constexpr int kBoxWidthPx = 560;
// Inside a box, from the left of its text: each axis's column, then the note on what a row is.
constexpr std::array<int, 3> kColumnsPx{110, 195, 280};
constexpr int kNotePx = 370;
// Between a title and the note that follows it.
constexpr int kTitleGapPx = 12;

fc::Vec3 degrees(const fc::Euler& e) {
    return {.x = fc::rad_to_deg(e.roll_rad),
            .y = fc::rad_to_deg(e.pitch_rad),
            .z = fc::rad_to_deg(e.yaw_rad)};
}

const char* state_text(fc::ArmState state) {
    switch (state) {
    case fc::ArmState::Disarmed:
        return "disarmed";
    case fc::ArmState::Armed:
        return "ARMED";
    case fc::ArmState::Failsafe:
        return "FAILSAFE";
    }
    return "?";
}

// What a hit that would have crashed a real quad was: how fast it hit, or how tilted it touched
// down, whichever was further over its limit.
const char* hit_text(const HardHit& hit) {
    if (hit.tilt_rad / kHardLandingTiltRad > hit.speed_mps / kHardHitSpeedMps) {
        return TextFormat("landed tilted %.0f deg: would crash a real quad",
                          num(fc::rad_to_deg(hit.tilt_rad)));
    }
    const char* what = hit.what == HardHit::What::Surface ? "a hoop" : "the ground";
    return TextFormat("hit %s at %.1f m/s: would crash a real quad", what, num(hit.speed_mps));
}

// How tall a box is for a title line and `rows` lines under it: the padding round them, and the
// lines, less the gap under the last one.
constexpr int box_height(int rows) {
    return (2 * kPadPx) + ((rows + 1) * kLinePx) - (kLinePx - kFontPx);
}

// One box of the HUD's numbers: drawn first, big enough for a title line and `rows` lines under
// it, then filled in a line at a time.
class Section {
public:
    Section(int top, int rows) : top_(top), height_(box_height(rows)), y_(top + kPadPx) {
        draw_box(Rectangle{static_cast<float>(kMarginPx), static_cast<float>(top_),
                           static_cast<float>(kBoxWidthPx), static_cast<float>(height_)});
    }

    // The title line: the section's name and a note on what it shows, and with `axes`, each
    // axis's name over its column.
    void title(const char* name, const char* about, bool axes = false) {
        text(name, x_, y_, kText);
        if (axes) {
            for (std::size_t i = 0; i < kAxes.size(); ++i) {
                text(kAxes[i], x_ + kColumnsPx[i], y_, kLabel);
            }
            note(about, x_ + kNotePx, y_);
        } else {
            note(about, x_ + MeasureText(name, kFontPx) + kTitleGapPx, y_);
        }
        y_ += kLinePx;
    }

    // A line of text across the box, with a note at the end if there's room for one.
    void line(const char* s, Color colour = kText, const char* about = "") {
        text(s, x_, y_, colour);
        note(about, x_ + kNotePx, y_);
        y_ += kLinePx;
    }

    // A row's name, its number in each axis's column (the first `columns` of them, the rest
    // dashes), and a note on what it is.
    void row(const char* name, fc::Vec3 v, const char* format, const char* about,
             std::size_t columns = 3) {
        text(name, x_, y_, kLabel);
        for (std::size_t i = 0; i < kAxes.size(); ++i) {
            const char* value = i < columns ? TextFormat(format, num(axis_of(v, i))) : "--";
            text(value, x_ + kColumnsPx[i], y_, i < columns ? kText : kLabel);
        }
        note(about, x_ + kNotePx, y_);
        y_ += kLinePx;
    }

    // Where the next box goes, under this one.
    [[nodiscard]] int next_top() const {
        return top_ + height_ + kBoxGapPx;
    }

private:
    int top_;
    int height_;
    int x_{kMarginPx + kPadPx};
    int y_;
};

// What the status box's last line says, the most urgent first: a hit that would have crashed a
// real quad, a lost radio link, then why it won't arm.
void status_message(Section& box, const Input& in) {
    const fc::State& c = in.sim->controller;
    if (in.hit) {
        box.line(hit_text(*in.hit), kAlert);
    } else if (c.arm_state == fc::ArmState::Failsafe) {
        box.line(
            TextFormat("radio link lost %.1f s ago: levelling, then motors off", num(c.failsafe_s)),
            kAlert);
    } else if (c.arm_state == fc::ArmState::Disarmed) {
        box.line(TextFormat("won't arm: %s", fc::to_string(c.arm_block)), kLabel);
    } else {
        box.line("flying on the sticks", kLabel);
    }
}

} // namespace

void draw_numbers(const Input& in) {
    const SimSnapshot& s = *in.sim;
    const fc::State& c = s.controller;

    Section status(kMarginPx, 3);
    status.title("STATUS", "the quad, the radio and the simulation");
    status.line(TextFormat("%s   %s mode   radio %s%s", state_text(c.arm_state),
                           c.mode == fc::Mode::Acro ? "acro" : "angle",
                           in.radio.empty() ? "none" : in.radio.c_str(),
                           s.paused ? "   PAUSED" : ""));
    status.line(TextFormat("sim %.0f steps/s   screen %d fps   time %.1f s", num(in.loop_hz),
                           in.fps, static_cast<double>(s.time_us) / 1e6),
                kLabel);
    status_message(status, in);

    Section attitude(status.next_top(), 3);
    attitude.title("ATTITUDE", "which way it points, degrees", true);
    attitude.row("true", degrees(fc::to_euler(s.quad.attitude)), "%+.1f", "the quad's real angle");
    attitude.row("estimate", degrees(fc::to_euler(c.attitude)), "%+.1f", "what the FC works out");
    const fc::Vec3 asked{.x = c.command.roll_deg, .y = c.command.pitch_deg, .z = 0.0F};
    attitude.row("asked", asked, "%+.1f", "angle mode's target", c.mode == fc::Mode::Angle ? 2 : 0);

    Section rotation(attitude.next_top(), 2);
    rotation.title("ROTATION", "how fast it turns, deg/s", true);
    rotation.row("aim", c.rate_setpoint_dps, "%+.0f", "what the rate loop wants");
    rotation.row("gyro", c.gyro_dps, "%+.0f", "what the gyro measures");

    Section pid(rotation.next_top(), 4);
    pid.title("PID", "its correction, +-1 is all", true);
    pid.row("P", {.x = c.pid[0].p, .y = c.pid[1].p, .z = c.pid[2].p}, "%+.3f",
            "from the error now");
    pid.row("I", {.x = c.pid[0].i, .y = c.pid[1].i, .z = c.pid[2].i}, "%+.3f",
            "from error that lasts");
    pid.row("D", {.x = c.pid[0].d, .y = c.pid[1].d, .z = c.pid[2].d}, "%+.3f",
            "damps fast changes");
    pid.row("F", {.x = c.pid[0].f, .y = c.pid[1].f, .z = c.pid[2].f}, "%+.3f",
            "from the sticks' speed");

    Section flight(pid.next_top(), 2);
    flight.title("MOTORS AND FLIGHT", "what the motors get, and where the quad goes");
    flight.line(TextFormat("motors   %.2f   %.2f   %.2f   %.2f", num(c.motors.m[0]),
                           num(c.motors.m[1]), num(c.motors.m[2]), num(c.motors.m[3])),
                kText, "0 off to 1 full, motors 1-4");
    flight.line(TextFormat("height %.1f m   speed %.1f m/s   climb %+.1f m/s",
                           num(-s.quad.position_m.z), num(fc::length(s.quad.velocity_mps)),
                           num(-s.quad.velocity_mps.z)));
}

} // namespace sim::hud
