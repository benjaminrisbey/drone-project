#!/usr/bin/env bash
# Installs the tools to build, test, lint and document this project on Ubuntu 24.04.
# Run as root.
#
#   sudo scripts/install-tools-ubuntu.sh            everything
#   sudo scripts/install-tools-ubuntu.sh base cpp   only some groups
#
# Groups:
#   base   git, curl, Python, pipx, clang-format, pre-commit, and the scripts' two linters,
#          ruff and shellcheck (always installed)
#   cpp       C++ compiler, CMake, Ninja, clang-tidy, what raylib needs to build the simulator,
#             and dosfstools (mkfs.fat, fsck.fat) for scripts/check-flight-log.sh
#   firmware  the Arm compiler (Arm's own release, the one Nix uses), CMake, Ninja, and OpenOCD
#             and gdb-multiarch to flash and debug the board; dfu-util to flash the Lucid H7
#             through its USB socket
#   docs      Zensical, which builds the wiki
#   configurator  Node and npm, which build and test the settings page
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
ZENSICAL_VERSION=0.1.2 # same version as flake.nix (nixpkgs)
# The scripts' linters, from PyPI for the same reason, at the versions nixpkgs has in flake.lock.
# PyPI's shellcheck-py is shellcheck's own release in a Python package: its first three numbers
# are shellcheck's version.
SHELLCHECK_PY_VERSION=0.11.0.1
RUFF_VERSION=0.17.4

# The Arm compiler comes from Arm's own release rather than apt (Ubuntu's is GCC 13), pinned to the
# release nixpkgs builds gcc-arm-embedded from in flake.lock, so CI, the dev container and
# `nix develop` all build the firmware with the same release. When flake.lock moves to a newer
# one, update the version to match (`nix eval --inputs-from . nixpkgs#gcc-arm-embedded.src`) and
# take the checksums from the .sha256asc file Arm publishes next to each tarball. They can differ
# from nixpkgs': Arm uploaded 15.3.rel2 again on 2026-10-12, three days after nixpkgs pinned the
# first upload, which only nixpkgs' cache still has.
ARM_TOOLCHAIN_VERSION=15.3.rel2
ARM_TOOLCHAIN_SHA256_X86_64=463df9665c246fa13bab2102115bbf83440661b6eb70b44f3dfd4712ca30037a
ARM_TOOLCHAIN_SHA256_AARCH64=a0dc18893171d39dec82fd8d57eeab3da836fd3df4b61978db3eccbf4a6bb948

# Node comes from nodejs.org rather than apt (Ubuntu's is too old for the settings page's tools),
# at the version nixpkgs has in flake.lock. The checksums are the release's own:
# https://nodejs.org/dist/v<version>/SHASUMS256.txt.
NODE_VERSION=24.22.2
NODE_SHA256_X64=48cc0e21e048790e54c0cf5749c2725005313d652651c40b7a21feb9697aaf75
NODE_SHA256_ARM64=eb187837a2230d4047161ac0be008584e16b46f726e9c9490ee35dc6b17d9ba8

all_groups=(base cpp firmware docs configurator)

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
    apt_packages+=(build-essential cmake ninja-build pkg-config gdb dosfstools)
    # raylib, which CMake downloads and builds for the simulator, draws with OpenGL in an X11 or
    # Wayland window.
    apt_packages+=(libx11-dev libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev
        libgl1-mesa-dev libwayland-dev libxkbcommon-dev wayland-protocols)
fi
if wants firmware; then
    # Ubuntu's dfu-util comes with a udev rule (60-dfu-util.rules) that lets whoever is sitting
    # at the computer reach an STM32's USB loader without root. Nix's has none, so
    # scripts/udev/70-drone-project.rules has the same rule.
    apt_packages+=(cmake ninja-build openocd gdb-multiarch dfu-util)
fi

apt-get update
apt-get install -y --no-install-recommends "${apt_packages[@]}"

if wants firmware; then
    case "$(uname -m)" in
        x86_64) arm_host=x86_64 arm_sha256=${ARM_TOOLCHAIN_SHA256_X86_64} ;;
        aarch64 | arm64) arm_host=aarch64 arm_sha256=${ARM_TOOLCHAIN_SHA256_AARCH64} ;;
        *)
            echo "error: no Arm toolchain build for $(uname -m)" >&2
            exit 1
            ;;
    esac
    arm_name="arm-gnu-toolchain-${ARM_TOOLCHAIN_VERSION}-${arm_host}-arm-none-eabi"
    arm_url="https://gitlab.arm.com/api/v4/projects/tooling%2Fgnu-toolchains-for-arm/packages"
    arm_url+="/generic/gnu-toolchain/${ARM_TOOLCHAIN_VERSION}/${arm_name}.tar.xz"
    arm_tarball="/tmp/${arm_name}.tar.xz"
    curl -fsSL -o "${arm_tarball}" "${arm_url}"
    echo "${arm_sha256}  ${arm_tarball}" | sha256sum --check --quiet
    rm -rf /opt/arm-gnu-toolchain
    mkdir -p /opt/arm-gnu-toolchain
    tar -xJf "${arm_tarball}" -C /opt/arm-gnu-toolchain --strip-components=1
    rm "${arm_tarball}"
    ln -sf /opt/arm-gnu-toolchain/bin/arm-none-eabi-* /usr/local/bin/
fi

if wants configurator; then
    case "$(uname -m)" in
        x86_64) node_arch=x64 node_sha256=${NODE_SHA256_X64} ;;
        aarch64 | arm64) node_arch=arm64 node_sha256=${NODE_SHA256_ARM64} ;;
        *)
            echo "error: no Node build for $(uname -m)" >&2
            exit 1
            ;;
    esac
    node_name="node-v${NODE_VERSION}-linux-${node_arch}"
    node_tarball="/tmp/${node_name}.tar.xz"
    curl -fsSL -o "${node_tarball}" "https://nodejs.org/dist/v${NODE_VERSION}/${node_name}.tar.xz"
    echo "${node_sha256}  ${node_tarball}" | sha256sum --check --quiet
    # Clear out any npm already there first (GitHub's runners ship one in /usr/local): unpacking
    # over it mixes old and new files, and npm then fails with "Class extends value undefined".
    rm -rf /usr/local/lib/node_modules/npm /usr/local/lib/node_modules/corepack
    tar -xJf "${node_tarball}" -C /usr/local --strip-components=1 \
        "${node_name}/bin" "${node_name}/include" "${node_name}/lib" "${node_name}/share"
    rm "${node_tarball}"
fi

pipx install --force "clang-format==${CLANG_FORMAT_VERSION}"
pipx install --force "pre-commit==${PRE_COMMIT_VERSION}"
pipx install --force "shellcheck-py==${SHELLCHECK_PY_VERSION}"
pipx install --force "ruff==${RUFF_VERSION}"
if wants cpp; then
    pipx install --force "clang-tidy==${CLANG_TIDY_VERSION}"
fi
if wants docs; then
    pipx install --force "zensical==${ZENSICAL_VERSION}"
fi

echo
echo "Installed (${groups[*]}):"
clang-format --version
pre-commit --version
shellcheck --version | sed -n 's/^version: /shellcheck /p'
ruff --version
if wants cpp || wants firmware; then
    cmake --version | head -n 1
fi
if wants cpp; then
    clang-tidy --version | grep -m1 version
fi
if wants firmware; then
    arm-none-eabi-gcc --version | head -n 1
fi
if wants docs; then
    zensical --version
fi
if wants configurator; then
    echo "node $(node --version), npm $(npm --version)"
fi
