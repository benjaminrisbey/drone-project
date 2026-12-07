#!/usr/bin/env bash
# Installs the tools to build, test, lint and document this project on Ubuntu 24.04.
# Run as root.
#
#   sudo scripts/install-tools-ubuntu.sh            everything
#   sudo scripts/install-tools-ubuntu.sh base cpp   only some groups
#
# Groups:
#   base   git, curl, pipx, clang-format, pre-commit (always installed)
#   cpp    C++ compiler, CMake, Ninja, clang-tidy
#
# Each part of the project adds its own group here when it moves in. CI installs only the
# groups a job needs, so jobs start quickly.
#
# This one script defines the toolchain for:
#   - the dev container (.devcontainer/Dockerfile), which installs everything
#   - CI (.github/workflows/ci.yml)
#   - anyone on Ubuntu or WSL2 who prefers a native setup
#
# NixOS/Nix users get the same tools from flake.nix instead. Keep the two in step.
set -euo pipefail

# clang-format and clang-tidy come from PyPI rather than apt so their versions are pinned
# exactly: different versions format and lint the same code differently. Same major version
# as flake.nix.
CLANG_FORMAT_VERSION=21.1.8
CLANG_TIDY_VERSION=21.1.6
PRE_COMMIT_VERSION=4.7.0

all_groups=(base cpp)

if [ "$(id -u)" -ne 0 ]; then
    echo "error: run this script as root (sudo $0)" >&2
    exit 1
fi

groups=("$@")
if [ "${#groups[@]}" -eq 0 ]; then
    groups=("${all_groups[@]}")
fi
for group in "${groups[@]}"; do
    case " ${all_groups[*]} " in
        *" ${group} "*) ;;
        *)
            echo "error: unknown group '${group}' (known: ${all_groups[*]})" >&2
            exit 1
            ;;
    esac
done

wants() {
    [ "$1" = base ] && return 0
    case " ${groups[*]} " in
        *" $1 "*) return 0 ;;
        *) return 1 ;;
    esac
}

export DEBIAN_FRONTEND=noninteractive
export PIPX_HOME=/opt/pipx PIPX_BIN_DIR=/usr/local/bin

apt_packages=(git ca-certificates curl xz-utils pipx python3)
if wants cpp; then
    apt_packages+=(build-essential cmake ninja-build pkg-config gdb)
fi

apt-get update
apt-get install -y --no-install-recommends "${apt_packages[@]}"

pipx install --force "clang-format==${CLANG_FORMAT_VERSION}"
pipx install --force "pre-commit==${PRE_COMMIT_VERSION}"
if wants cpp; then
    pipx install --force "clang-tidy==${CLANG_TIDY_VERSION}"
fi

echo
echo "Installed (${groups[*]}):"
clang-format --version
pre-commit --version
if wants cpp; then
    cmake --version | head -n 1
    clang-tidy --version | grep -m1 version
fi
