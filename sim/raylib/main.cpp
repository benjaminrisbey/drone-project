// The raylib simulator: a simulated quadcopter flown with the radio, for trying the flight
// controller out quickly. Flat ground and a few hoops, seen from the quad's own camera, and the
// numbers the controller works with on screen.
//
// Every frame: read the radio (input/), run as many fixed steps (125 us each) as the frame paid
// for, then draw the scene (scene/) and the HUD over it (hud/). The steps run in a sim::SimRunner
// (sim_runner.hpp), as they do in Unreal: each is sim::step(), in which a simulated, noisy IMU
// reads the quad, the flight controller turns that reading and the sticks into motor commands, and
// the quad's motors and body respond. The MODE switch picks angle mode when it's down, where the
// sticks set a tilt and the quad levels itself when they are let go, or acro in the middle or up,
// where they set rotation rates: as Betaflight is set up on the real quad. The
// motors only run once armed: ARM switched off, then on with the throttle down. Losing the radio
// link levels the quad for a second, then stops the motors. The hoops are solid: the quad bounces
// off them, as off the ground.
//
// Keys: R reset, P pause, Esc quit.

#include "hud/hud.hpp"
#include "input/joystick.hpp"
#include "scene/scene.hpp"
#include "scene/test_level.hpp"

#include <sim/quad.hpp>
#include <sim/rate_counter.hpp>
#include <sim/sim_runner.hpp>
#include <sim/world.hpp>

#include <raylib.h>

#include <algorithm>
#include <cstdio>
#include <optional>
#include <vector>

namespace {

constexpr int kWindowWidth = 1280;
constexpr int kWindowHeight = 720;

// The frame rate when the monitor's can't be read. The step rate doesn't depend on it.
constexpr int kNormalFps = 60;

// How long the note that a hit would have crashed a real quad stays up.
constexpr float kHitNoteS = 3.0F;

// The note that a hit would have crashed a real quad: the last such hit, for a few seconds.
struct HitNote {
    std::optional<sim::HardHit> hit;
    float left_s{};

    void update(const sim::SimEvents& events, float frame_time) {
        if (events.hard_hit) {
            hit = events.hard_hit;
            left_s = kHitNoteS;
        }
        left_s = std::max(left_s - frame_time, 0.0F);
    }

    [[nodiscard]] std::optional<sim::HardHit> shown() const {
        return left_s > 0.0F ? hit : std::nullopt;
    }
};

// Flies the quad until the window is closed. What lives on the graphics card (the ground) is made
// in here, so it's let go before main() closes the window.
void run() {
    const sim::GroundTiles ground;
    // The hoops: what the quad hits, and what is drawn, are the same triangles.
    const std::vector<sim::Triangle> hoops = sim::gate_triangles(sim::test_level_gates());
    const sim::World world{hoops};
    sim::SimRunner runner;
    runner.set_surfaces(&world);

    sim::RateCounter loop;
    HitNote note;

    while (!WindowShouldClose()) {
        const sim::SimCommands commands{.reset = IsKeyPressed(KEY_R),
                                        .toggle_pause = IsKeyPressed(KEY_P)};

        const sim::RadioReading radio = sim::read_radio();
        const float frame_time = GetFrameTime();
        const sim::SimSnapshot snapshot = runner.advance(frame_time, radio.rc, commands);
        loop.add(snapshot.steps, frame_time);
        note.update(snapshot.events, frame_time);

        BeginDrawing();
        sim::draw_scene(sim::fpv_camera(snapshot.quad), ground, hoops);
        sim::hud::draw({.sim = &snapshot,
                        .sticks = radio.sticks,
                        .radio = radio.link,
                        .hit = note.shown(),
                        .loop_hz = loop.rate(),
                        .fps = GetFPS()});
        EndDrawing();
    }
}

} // namespace

int main() {
    SetConfigFlags(FLAG_MSAA_4X_HINT | FLAG_WINDOW_RESIZABLE | FLAG_VSYNC_HINT);
    InitWindow(kWindowWidth, kWindowHeight, "drone sim");
    if (!IsWindowReady()) {
        // No screen to open a window on: the dev container, or a shell on another computer.
        // raylib has said why, above. Carrying on crashed at the first thing that needs a window.
        std::fputs("drone_sim: couldn't open a window. It needs a screen: run it on the computer "
                   "you are sitting at, not in the dev container or over a remote shell.\n",
                   stderr);
        return 1;
    }
    SetWindowMinSize(kWindowWidth / 2, kWindowHeight / 2);
    sim::set_up_joystick();
    const int refresh = GetMonitorRefreshRate(GetCurrentMonitor());
    SetTargetFPS(refresh > 0 ? refresh : kNormalFps);
    run();
    CloseWindow();
    return 0;
}
