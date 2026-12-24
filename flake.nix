{
  description = "Development shell for the drone project (NixOS and Nix users)";

  inputs.nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";

  outputs =
    { self, nixpkgs }:
    let
      systems = [
        "x86_64-linux"
        "aarch64-linux"
        "x86_64-darwin"
        "aarch64-darwin"
      ];
      forAllSystems = f: nixpkgs.lib.genAttrs systems (system: f nixpkgs.legacyPackages.${system});
    in
    {
      # `nix develop` gives the same tools that scripts/install-tools-ubuntu.sh installs for the
      # dev container and CI. Keep the two in step. Each part of the project adds its own tools
      # here when it moves in.
      devShells = forAllSystems (pkgs: {
        default = pkgs.mkShell {
          packages = with pkgs; [
            # Build
            cmake
            ninja
            pkg-config
            gdb

            # Formatting and static analysis: clang-format and clang-tidy, pinned to major
            # version 21 on every platform so everyone's tools agree with CI.
            llvmPackages_21.clang-tools
            pre-commit

            # The scripts' linters, which pre-commit runs: shellcheck for the shell scripts and
            # ruff for the Python ones (scripts/install-tools-ubuntu.sh pins the same versions)
            shellcheck
            ruff

            # The firmware: the Arm compiler (scripts/install-tools-ubuntu.sh pins the same
            # release), OpenOCD to flash the board, and dfu-util to flash the Lucid H7 through
            # its USB socket (on Linux it also needs scripts/udev/70-drone-project.rules)
            gcc-arm-embedded
            openocd
            dfu-util

            # The wiki (docs/)
            zensical

            # The settings page (configurator/): Node and npm
            nodejs_24

            # The scripts written in Python (scripts/): they use only what comes with it
            python3

            # scripts/check-flight-log.sh: mkfs.fat and fsck.fat, for the flight log's FAT32
            dosfstools
          ];

          # Libraries CMake finds instead of downloading (see cmake/Dependencies.cmake).
          buildInputs = with pkgs; [
            raylib
            catch2_3
          ];
        };
      });
    };
}
