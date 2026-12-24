# Contributing

Thanks for helping. This page is everything you need to get a change merged. Set up your machine
first: see [Getting set up](README.md#getting-set-up).

## Workflow

1. **Pick or open an issue.** Every piece of work has one, with a "done when" line. Issues
   labelled `good first issue` are small and well explained.
2. **Branch from `main`.** Name it `<type>/<short-description>`, e.g. `feat/crsf-parser`,
   `fix/gyro-axis-sign`, `docs/setup-windows`.
3. **Commit small, working steps.** The pre-commit hooks format the C++, lint the shell scripts
   (shellcheck) and the Python ones (ruff), and check each commit message. They don't format
   the settings page's TypeScript: run `npm run format` there.
4. **Open a pull request early**, as a draft if it isn't ready, and fill in the template. Keep it
   small: a few hundred lines is easy to review, two thousand is not.
5. **CI must pass.** Only the checks for the folders you changed run, so a docs change doesn't
   wait for the firmware build ([what CI checks](#what-ci-checks)). Once the team has formed, one
   other person must approve too.
6. **Squash-merge.** The pull-request title becomes the one commit on `main`, so it must follow
   the [commit format](#commit-messages). The branch is deleted automatically.

Nobody pushes straight to `main`; GitHub blocks it.

## What CI checks

`.github/workflows/ci.yml` runs a job for each part, and `.github/path-filters.yml` says which
files each one cares about. A change to the shared tooling (CI's files, `flake.nix`,
`flake.lock`, `scripts/install-tools-ubuntu.sh`) runs them all.

| Job | What it does |
|---|---|
| Format and file checks | Every pre-commit hook, on every file; then `scripts/tests/run.sh`, the flash scripts against a pretend board |
| C++ lint | `scripts/run-clang-tidy.sh` |
| Host build and tests | `host-debug` and `host-asan` on Linux, `host-msvc` on Windows: build, then `ctest` |
| Firmware | The Lucid H7's two presets; the sizes in the job summary, and the Lucid H7's release build kept for download |
| Settings page | `npm run format:check`, `npm test`, `npm run build` |
| Settings link | `scripts/check-settings-link.sh`, when either side changes |
| Flight log | `scripts/check-flight-log.sh`: a simulated flight logged onto a FAT32 image, checked by `fsck.fat` and decoded by Betaflight's `blackbox_decode` |
| Dev container | Builds `.devcontainer/Dockerfile` on x86-64 and on arm64, then starts every tool in it as its user (`.devcontainer/check-tools.sh`) |
| Wiki | `zensical build --strict`, the built wiki kept for download; on `main`, published |
| CI ok | Passes when every job above passed or was skipped |

`main` requires two checks: CI ok, and Conventional title, from `pr-title.yml`, which checks the
pull request's title against the [commit format](#commit-messages). Every C++ build in CI treats
warnings as errors (`-DDRONE_WARNINGS_AS_ERRORS=ON`), which a local build doesn't unless you add
it.

A new push to a pull request cancels the run before it. On `main` every commit has a run of its
own, and none is cancelled. There the wiki is built for every commit, and only the run of the
newest commit publishes it, so an older run that finishes late can't put an older wiki back.

What CI downloads is pinned to a commit, not a tag, which can be moved: each action in
`.github/workflows/`, each hook in `.pre-commit-config.yaml` and each library in
`cmake/Dependencies.cmake`. To move one on, look up the new tag's commit
(`git ls-remote <repository> 'refs/tags/<tag>*'`, taking the line ending `^{}` if there is one)
and change the comment beside it too.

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

The scope is the folder you changed: `flight_core`, `protocols`, `sim`, `firmware`,
`configurator`, `docs`, or `tools` for scripts and repository setup. A change to a part's tests
takes that part's scope. Leave it out if the change spans several.

Examples: `feat(flight_core): add the angle-mode controller`,
`fix(firmware): clamp the integral term while disarmed`, `docs: add the rig design page`.

## Code style

- **Formatting is automatic.** clang-format 21 runs on every commit (and on save in VS Code). Don't
  hand-format. VS Code formats through clangd, so it needs clangd 21 to agree with the commit
  hook: `nix develop` has it, and on Ubuntu or in the dev container it's `clangd-21` from
  [apt.llvm.org](https://apt.llvm.org). The one the extension offers to download is the newest,
  which can format differently; the commit hook then puts it right. The settings page is
  TypeScript, formatted by Prettier: `npm run format` in `configurator/`. Its own rules are on the
  wiki's [settings page](docs/configurator/index.md#changing-it) page.
- **clang-tidy** checks C++ in CI, with every finding treated as an error. If a check is wrong for
  us, turn it off in `.clang-tidy` with a comment saying why. It checks the code that builds on
  the PC: `flight_core/`, `protocols/`, `firmware/core/`, `sim/core/`, `sim/raylib/` and the
  Unreal bridge, with every part's tests, but not the firmware's hardware code (`app/`, `bsp/`,
  `chip/`, `devices/`, `hal/`) or Unreal's own code.
- **Naming:** `CamelCase` types, `lower_case` functions and variables, private members end in `_`,
  constants start with `k` (`kMaxThrottle`). clang-tidy enforces this.
- **Where files go:**
  - A **library**, code other parts use (`flight_core`, `protocols`, `firmware/core`, `sim/core`,
    the Unreal bridge), keeps what others use in `include/<name>/` and the code behind it in
    `src/`. Others include it with its name in front: `#include <fc/pid.hpp>`,
    `#include <sim/quad.hpp>`. Inside the library, its own headers are `#include "sim/quad.hpp"`.
  - A **program** (the raylib simulator and the firmware) keeps each header next to its
    source, in a folder for each of its parts, and includes them by folder:
    `#include "hud/style.hpp"`.
  - **Tests** go in the part's own `tests/` folder (`flight_core/tests/`, `firmware/tests/`,
    `sim/tests/`, `configurator/tests/`), each file named after what it tests.
- **Code that runs on the microcontroller** (`flight_core/`, `protocols/`, `firmware/`): no heap
  allocation, no exceptions, no RTTI. The build turns exceptions and RTTI off for these folders on
  the PC too, with GCC and Clang (not MSVC), so a mistake fails your local build, not just the
  firmware.
- **Tests:** new behaviour comes with a test, or the pull request says why it can't have one.

## Writing the wiki

The wiki is the Markdown in `docs/`. To add a page, write a `.md` file there; that's all. A folder
is a section of the sidebar, and its `index.md` is the section's own page. Pages are in
alphabetical order, and each page's title is its first `# heading`. Preview with `zensical serve`
(see the [README](README.md#the-wiki)); CI checks the links between the wiki's pages. One of the
commit hooks, `scripts/check-links.py`, checks the rest: the links in this file and the READMEs,
and the wiki's links to files in this repository. Nothing checks links to other websites.

Keep it short, or nobody reads it:

- **One page, one topic,** and the most useful thing first.
- **Say each thing once.** If another page already covers it, link to that page.
- **Leave out what the code already says.** Explain what it doesn't: why it's built this way, how
  to use it, what to watch out for.
- **Nothing private:** the wiki is public. No names, order numbers or addresses.

## Safety

Props off for all bench work and for any untested firmware change. Motors with propellers on only
ever run firmware that CI built from a tagged release and that has been checked on the bench with
the props off: arming, disarming, failsafe when the radio is switched off, and each motor's place
and direction.

## Questions

Open an issue with the `question` label, or ask on the pull request you're working on.
