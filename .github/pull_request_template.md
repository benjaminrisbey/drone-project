<!-- Title: Conventional Commits style, e.g. "feat(sim): add wind model". It becomes the commit message on main. -->

## What and why

<!-- What does this change, and why? Link the issue: "Closes #12". -->

## How it was tested

- [ ] Unit tests (`ctest --preset host-debug`)
- [ ] The settings page's tests (`npm test` in `configurator/`)
- [ ] The settings link, page against firmware (`scripts/check-settings-link.sh`)
- [ ] The flight log, decoded by Betaflight's decoder (`scripts/check-flight-log.sh`)
- [ ] Simulator
- [ ] Bench, props off
- [ ] Rig
- [ ] Flight
- [ ] Not applicable (docs or tooling only)

<!-- For anything beyond unit tests, say what you did and what you saw. -->

## Checklist

- [ ] New behaviour has tests, or I have said above why it cannot be tested automatically
- [ ] No heap allocation, exceptions or RTTI added to code that runs on the microcontroller
- [ ] If a public interface between parts changed, its owners in CODEOWNERS have agreed
- [ ] Docs updated if behaviour or setup changed
