# Contributing

Thanks for helping. This page is everything you need to get a change merged. Set up your machine
first: see [Getting set up](README.md#getting-set-up).

## Workflow

1. **Pick or open an issue.** Every piece of work has one, with a "done when" line. Issues
   labelled `good first issue` are small and well explained.
2. **Branch from `main`.** Name it `<type>/<short-description>`, e.g. `feat/crsf-parser`,
   `fix/gyro-axis-sign`, `docs/setup-windows`.
3. **Commit small, working steps.** The pre-commit hooks format the code and check each commit
   message.
4. **Open a pull request early**, as a draft if it isn't ready, and fill in the template. Keep it
   small: a few hundred lines is easy to review, two thousand is not.
5. **CI must pass.** Only the checks for the folders you changed run, so a docs change doesn't
   wait for the firmware build. Once the team has formed, one other person must approve too.
6. **Squash-merge.** The pull-request title becomes the one commit on `main`, so it must follow
   the [commit format](#commit-messages). The branch is deleted automatically.

Nobody pushes straight to `main`; GitHub blocks it.

## Commit messages

[Conventional Commits](https://www.conventionalcommits.org):

```text
<type>(<scope>): <what changed, imperative, lower case>
```

| Type | Use for |
|---|---|
| `feat` | New behaviour |
| `fix` | Bug fix |
| `test` | Tests only |
| `refactor` | Code change with no behaviour change |
| `perf` | Performance |
| `docs` | Documentation, including the wiki |
| `build`, `ci` | Build system, dependencies, CI |
| `chore` | Anything else that is not code behaviour |

The scope is the folder you changed: `flight_core`, `sim`, `firmware`, `tests`, `configurator`,
`docs`, or `tools` for scripts and repository setup. Leave it out if the change spans several.

Examples: `feat(flight_core): add the angle-mode controller`,
`fix(firmware): clamp the integral term while disarmed`, `docs: add the rig design page`.

## Code style

- **Formatting is automatic.** clang-format 21 runs on every commit (and on save in VS Code). Don't
  hand-format.
- **clang-tidy** checks C++ in CI, with every finding treated as an error. If a check is wrong for
  us, turn it off in `.clang-tidy` with a comment saying why.
- **Naming:** `CamelCase` types, `lower_case` functions and variables, private members end in `_`,
  constants start with `k` (`kMaxThrottle`). clang-tidy enforces this.
- **Code that runs on the microcontroller** (`flight_core/`, `firmware/`): no heap allocation, no
  exceptions, no RTTI. The build turns exceptions and RTTI off for these folders on the PC too, so
  a mistake fails your local build, not just the firmware.
- **Tests:** new behaviour comes with a test, or the pull request says why it can't have one.

## Safety

Props off for all bench work and for any untested firmware change. Motors with propellers on only
ever run firmware that CI built from a tagged release and that has passed the bench checklist with
the props off. The full rules move into the wiki in `docs/` with the rest of the documentation.

## Questions

Open an issue with the `question` label, or ask on the pull request you're working on.
