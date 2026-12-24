# The raylib window

`drone_sim`, in
[`sim/raylib/`](https://github.com/benjaminrisbey/drone-project/tree/main/sim/raylib), is a plain
window for tuning and checking `flight_core`, not a game: it shows what the controller sees and
decides beside what the quad does. The physics and the step loop are [`sim_core`](index.md); the
window only reads the radio and the keys, and draws.

## Running it

[Build](https://github.com/benjaminrisbey/drone-project#building-and-testing) with the
`host-debug` preset, then, from the repository's top folder:

```bash
./build/host-debug/sim/raylib/drone_sim
```

It needs a window, so not the dev container: started with no screen, it says so and stops.
Without a radio it opens, but
[the quad won't arm](3-using-it.md#the-radio); the radio mappings are Linux only so far. The
[README](https://github.com/benjaminrisbey/drone-project/blob/main/sim/raylib/README.md) covers
the radio set-up, the keys, the screen and the files.

## One frame

Every frame, `main.cpp`:

1. **Reads the keys and the radio:** R and P as `SimCommands`, then `read_radio()` for the
   HUD's sticks and the controller's [`fc::RcInput`](3-using-it.md#the-radio).
2. **Advances the [runner](3-using-it.md#each-frame)** by the frame's time, and gets back a
   `SimSnapshot`.
3. **Draws the scene** from the quad's camera, with `draw_scene()`.
4. **Draws the HUD** over it, with `hud::draw()`.

## The parts

raylib stays in these: `sim_core` has [no window code](7-changing-it.md).

| Part | What it answers for |
|---|---|
| `main.cpp` | Opens the window and runs each frame |
| `input/` | Reading the radio: the joystick named as the radio, or else the first that isn't part of the laptop |
| `scene/` | The 3D view from the quad's camera, the [test level](#the-test-level) and the [frame](#from-our-axes-to-raylibs) it draws in |
| `hud/` | The numbers, the sticks and the keys over the view |

## From our axes to raylib's

The physics works in North, East, Down ([our axes](../flight-controller/1-conventions.md#axes));
raylib draws with y up. `to_screen()` in `scene/frames.hpp` is the one place they meet: raylib's
x is east, y up and z south. Draw anything new through it, as `to_raylib()` in `scene.cpp` does.
It has no raylib in it, so `sim_tests` can check it without a window
([`test_frames.cpp`](https://github.com/benjaminrisbey/drone-project/blob/main/sim/tests/raylib/test_frames.cpp)):
keep it that way.

## The test level

`scene/test_level.cpp` makes the hoops. `main.cpp` turns them into triangles with
`gate_triangles()` and gives the same ones to the runner's `sim::World` and to `draw_scene()`, so
what you see is what the quad hits. There are no [edges](2-what-it-hits.md#edges): if you fly
away, press R.

## Common changes

| Change | Where |
|---|---|
| Another radio | `input/joystick.cpp`: a mapping line in `kBoxerMapping` with the radio's GUID, its axes in the Boxer's order since `kLayout` is shared ([README](https://github.com/benjaminrisbey/drone-project/blob/main/sim/raylib/README.md#the-radio)) |
| Another level | `scene/test_level.cpp` places the hoops, `kGateBoxes` in `test_level.hpp` shapes them. For [a map of your own](2-what-it-hits.md#a-map-of-your-own), make its triangles in `main.cpp`; the HUD will still call a hit on it "a hoop" (`hud/numbers.cpp`) |
| The camera | Fixed in `scene/scene.cpp`, with no setting: tilted up 25°, an 80° vertical field of view, the lens 6 cm ahead of the quad's middle |
| The stick feel | The rates, `rates.center_dps`, `rates.max_rate_dps` and `rates.expo` in `fc::Config` ([the rates](../flight-controller/3-settings.md#the-rates)), shared with Unreal and the quad |
| Other controller settings | A default in `fc::Config` ([changing them](../flight-controller/3-settings.md#changing-them)), though `loop_dt` is always the simulation's step here, 125 µs, and `calibration.samples` 8000. For this window alone, add `runner.set_config()` after `set_surfaces()` in `main.cpp`; it takes [only some of them](3-using-it.md#the-map-and-the-settings) |
