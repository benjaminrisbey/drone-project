#!/usr/bin/env bash
# Starts each tool the dev container should hold, and stops at the first that won't start. CI
# runs it inside the container it has just built (.github/workflows/ci.yml), as the user the
# container runs as. To run it yourself, inside the container:
#
#   .devcontainer/check-tools.sh
#
# scripts/install-tools-ubuntu.sh starts most of these itself when it finishes, but as root.
# This checks they are there for the user who will work with them. It doesn't check versions:
# that script pins those. A tool added to that script gets a line here.
set -euo pipefail

if [ "$(id -u)" -eq 0 ]; then
    echo "error: this is running as root. The tools must start for the container's own user," >&2
    echo "       \"ubuntu\"." >&2
    exit 1
fi

# starts <expected> <tool> [arguments]: runs the tool, and checks that what it prints has
# <expected> in it. Shows the line that does.
starts() {
    local expected="$1" answer line
    shift
    answer="$("$@" 2>&1 </dev/null)" || {
        echo "error: \"$*\" didn't start:" >&2
        echo "$answer" >&2
        exit 1
    }
    line="$(grep -m 1 -F -e "$expected" <<<"$answer")" || {
        echo "error: \"$*\" started, but didn't print \"$expected\":" >&2
        echo "$answer" >&2
        exit 1
    }
    printf '%-28s %s\n' "$*" "$line"
}

# has <tool>: for a tool with no way to ask its version, checks that it is there to run.
has() {
    local path
    path="$(command -v "$1")" || {
        echo "error: $1 isn't installed" >&2
        exit 1
    }
    printf '%-28s %s\n' "$1" "$path"
}

# The groups are the install script's.
# base
starts "git version" git --version
starts "curl " curl --version
starts "Python 3" python3 --version
starts "." pipx --version
starts "clang-format version" clang-format --version
starts "pre-commit" pre-commit --version
starts "version: " shellcheck --version
starts "ruff" ruff --version
# cpp
starts "g++" g++ --version
starts "cmake version" cmake --version
starts "." ninja --version
starts "LLVM version" clang-tidy --version
starts "GNU gdb" gdb --version
has mkfs.fat
has fsck.fat
# firmware
starts "arm-none-eabi-gcc" arm-none-eabi-gcc --version
starts "Open On-Chip Debugger" openocd --version
starts "GNU gdb" gdb-multiarch --version
starts "dfu-util" dfu-util --version
# docs
starts "." zensical --version
# configurator
starts "v" node --version
starts "." npm --version

echo
echo "Every tool started."
