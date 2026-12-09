"""The packs from Fab in Content/ThirdParty/ (README.md there says what each is): copy them in from
the Unreal project Fab put them in, and check a copy against the list of files it should have.

    python3 sim/unreal/Scripts/third_party.py copy --fab-staging DIR
    python3 sim/unreal/Scripts/third_party.py check
    python3 sim/unreal/Scripts/third_party.py list

copy   copies each pack's folder from its project's Content/ as it is, nothing inside changed, to
       Content/ThirdParty/<pack>/. DIR is the project's own folder, the one with the .uproject in.
       On Linux it copies with reflinks where the file system can (btrfs, XFS): seconds, and no
       extra space. A pack already there is left alone: delete its folder to copy it again.
       The packs' files still name each other by the folders they had in their own projects;
       Config/DefaultEngine.ini's [CoreRedirects] sends those names here.
check  compares the packs' folders in Content/ThirdParty/ with files.txt there: every file, and
       its size. Says what's missing, extra or different, and exits with 1 if anything is. Any
       other folder there is left out of it.
list   writes files.txt from what's in the packs' folders now, after adding or updating a pack.
"""

import argparse
import os
import platform
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
THIRD_PARTY = HERE.parent / "Content" / "ThirdParty"
LIST = THIRD_PARTY / "files.txt"

# Each pack: the project it comes from (the copy option naming it) and its folder there.
PACKS = {
    # Paragon: Agora and Monolith Environment comes as four folders, kept together here.
    "Paragon/ParagonProps": ("fab_staging", "Content/ParagonProps"),
    "Paragon/KiteDemo": ("fab_staging", "Content/KiteDemo"),
    "Paragon/SampleMap": ("fab_staging", "Content/SampleMap"),
    "Paragon/Lighting": ("fab_staging", "Content/Lighting"),
}

def copy_tree(source: Path, target: Path) -> None:
    if platform.system() == "Linux":
        subprocess.run(["cp", "-a", "--reflink=auto", str(source), str(target)], check=True)
    else:
        shutil.copytree(source, target)


def copy(args: argparse.Namespace) -> int:
    THIRD_PARTY.mkdir(parents=True, exist_ok=True)
    for pack, (project_option, folder) in PACKS.items():
        target = THIRD_PARTY / pack
        if target.exists():
            print(f"{pack}: already here, left alone")
            continue
        project = getattr(args, project_option)
        if project is None:
            print(f"{pack}: skipped (no --{project_option.replace('_', '-')} given)")
            continue
        source = Path(project).expanduser() / folder
        if not source.is_dir():
            print(f"{pack}: no {source}: add the pack to that project from Fab first")
            return 1
        print(f"{pack}: copying {source}")
        target.parent.mkdir(parents=True, exist_ok=True)
        copy_tree(source, target)
    print("Now check the copy: python3 sim/unreal/Scripts/third_party.py check")
    return 0


def files_here() -> dict[str, int]:
    """Every file of the packs in PACKS and its size, by its path in Content/ThirdParty/ with /
    between."""
    found = {}
    for pack in PACKS:
        for root, _, names in os.walk(THIRD_PARTY / pack):
            for name in names:
                path = Path(root) / name
                found[path.relative_to(THIRD_PARTY).as_posix()] = path.stat().st_size
    return found


def files_listed() -> dict[str, int]:
    listed = {}
    for line in LIST.read_text(encoding="utf-8").splitlines():
        size, relative = line.split(" ", 1)
        listed[relative] = int(size)
    return listed


def check(_: argparse.Namespace) -> int:
    listed = files_listed()
    found = files_here()
    missing = sorted(set(listed) - set(found))
    extra = sorted(set(found) - set(listed))
    different = sorted(p for p in set(listed) & set(found) if listed[p] != found[p])
    for title, paths in (("Missing", missing), ("Not in the list", extra),
                         ("A different size", different)):
        if paths:
            print(f"{title}: {len(paths)}")
            for path in paths[:20]:
                print(f"  {path}")
            if len(paths) > 20:
                print(f"  ... and {len(paths) - 20} more")
    if missing or extra or different:
        return 1
    packs = sorted({p.split("/", 1)[0] for p in listed})
    print(f"All {len(listed)} files there, the right size: {', '.join(packs)}.")
    return 0


def write_list(_: argparse.Namespace) -> int:
    found = files_here()
    LIST.write_text("".join(f"{found[p]} {p}\n" for p in sorted(found)), encoding="utf-8")
    print(f"Wrote {LIST}: {len(found)} files.")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    commands = parser.add_subparsers(dest="command", required=True)
    copying = commands.add_parser("copy", help="copy the packs in from their Fab projects")
    copying.add_argument("--fab-staging", dest="fab_staging",
                         help="the project with Paragon: Agora and Monolith Environment")
    copying.set_defaults(run=copy)
    commands.add_parser("check", help="check the copy against files.txt").set_defaults(run=check)
    commands.add_parser("list", help="write files.txt from the copy").set_defaults(run=write_list)
    args = parser.parse_args()
    return args.run(args)


if __name__ == "__main__":
    sys.exit(main())
