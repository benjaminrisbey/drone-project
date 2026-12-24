# What the quad hits

Every step, the quad is checked against the map: walls, floors and leaves. To the map it is a
ball 15 cm in radius, props included (`kQuadRadiusM`).

## Surfaces

A map is a `sim::Surfaces` (`surfaces.hpp`). The physics asks it three things and works out the
rest:

| Question | What it answers | Required |
|---|---|---|
| `deepest_contact()` | How deep the ball sits in the map, and which way is out | Yes |
| `floor_under()` | The highest [floor](#floors) the ball touches | No: none |
| `foliage()` | How thick the leaves are round it, from 0 to 1 | No: none |

There are two kinds:

- **`World` (`world.hpp`):** triangles, with no floors or foliage, for the raylib window and the
  tests. Flat triangles within 1 cm of the pad's height are dropped: the body handles the
  [flat ground](1-the-quad.md#the-flat-ground). So are triangles with no area (two corners the
  same, or all three in a line), which have no face to hit.
- **An Unreal level's own collision (`FUnrealSurfaces`):** with floors and foliage
  ([The Unreal simulator](5-unreal.md#the-game-module)).

## On contact

After the body moves, `collide()` (`world.hpp`) pushes the quad out of each contact, up to four
a step, and `bounce()` (`quad.hpp`) does the rest. The push stops half a millimetre short of
all the way out. A quad left exactly touching a roof isn't touching it as far as the next step
can tell: it fell for a few steps, landed again, and the accelerometer read a jolt each time.
Left a little way in, it is held up every step:

- **A hit,** faster than 0.5 m/s into the surface, sends 30 % of that speed back.
- **A touch,** slower, only stops it, so the quad can rest against a wall or on a roof without
  jitter.
- **Friction** slows a slide by up to half the push's speed.
- **Spin** dies away while touching (a 0.1 s time constant). A hit turns the quad at most about
  57° a second, or one scrape would set it spinning.
- **The accelerometer feels the push,** so resting on a roof it reads 1 g, as on the ground.

## Floors

On a map that answers `floor_under()`, a surface facing within 45° of straight up is a floor.
The quad stands on it as on the flat ground, centre at floor height, on whichever is higher. On a
`World`'s roofs the quad rests on its ball, 15 cm higher, and isn't set level.

The flat ground is at the pad's height unless the map moves it with `set_ground_z()` (not with
triangles), and always solid.

## Hard hits

A hit is hard, one that would have crashed a real quad, when it is faster than 3 m/s into the
surface, or the quad touches down on the ground or a floor tilted more than 45°. It is only
reported, in `SimEvents::hard_hit` ([each frame](3-using-it.md#each-frame)): the quad isn't
disarmed or reset.

When a frame has several, the one reported is the hardest: the one with the largest of its
speed over 3 m/s and its tilt over 45°.

## Foliage

Leaves and bushes slow and shake the quad but never stop it (`foliage.hpp`, `FoliageParams`).
A quad resting on the ground is left alone.

- **A drag:** flown straight through, the quad loses 2 m/s for every metre of the thickest
  leaves, whatever its speed. The accelerometer feels it.
- **A shake:** a random twist, mostly roll and pitch, growing with thickness and speed: a smooth
  wobble the controller can fight, not a buzz its
  [D term](../flight-controller/3-settings.md#the-rate-loop) would amplify.

## Edges

A runner can have edges: north and east limits, in metres from the pad (`set_bounds()`). A quad
past one after a frame's steps, at any height, goes back on the pad, disarmed, as after a
[reset](3-using-it.md#the-map-and-the-settings); `SimEvents::left_map` says so, and the Unreal
game shows "Left the map: back on the pad" for 3 s.

## A map of your own

For triangles (metres, in the [world frame](../flight-controller/1-conventions.md#axes), from
the pad), build a `World`, like the raylib window's
[`main.cpp`](https://github.com/benjaminrisbey/drone-project/blob/main/sim/raylib/main.cpp). The
last line adds edges:

```cpp
#include <sim/sim_runner.hpp>
#include <sim/world.hpp>

#include <vector>

const std::vector<sim::Triangle> triangles = load_my_map(); // your own loader
const sim::World world(triangles);
sim::SimRunner runner;
runner.set_surfaces(&world);                  // only a pointer: keep the World alive
runner.set_bounds(sim::bounds_of(triangles)); // optional: edges round all the corners
```

The edges must take in the pad, or the quad goes back to it every frame and never arms.

Otherwise, derive from `sim::Surfaces`, as `FUnrealSurfaces` does, answering from every overlap
with `deepest_wall()` and `highest_floor()` so a floor isn't also a wall, and make floors solid,
as in
[`test_floors.cpp`](https://github.com/benjaminrisbey/drone-project/blob/main/sim/tests/test_floors.cpp):
a single sheet can come back as a wall.
