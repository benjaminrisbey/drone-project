#!/usr/bin/env python3
"""Checks the links in our Markdown that nothing else checks.

The wiki's own build (`zensical build --strict`) checks the links between the wiki's pages,
headings included. That leaves two kinds, which this checks in every Markdown file in git:

  - Relative links in the files GitHub shows: README.md, CONTRIBUTING.md and each part's README.
    The file or folder must exist. If the link names a heading (`file.md#a-heading`), the file
    must have it.
  - Links to this repository on GitHub, which the wiki uses to point at code:
    `https://github.com/<us>/<repository>/blob/main/<path>`, `.../tree/main/<path>`, or the
    repository's front page with a `#heading` of the README. The path and the heading must exist
    here.

Links to other websites aren't checked: that would need the network, and fail when a site is down.

    scripts/check-links.py

It prints each broken link as `file:line: ...` and fails if there are any. The commit hooks run
it (.pre-commit-config.yaml), so CI does too. It needs nothing but Python 3.11 or newer.
"""

import pathlib
import re
import subprocess
import sys
import tomllib

ROOT = pathlib.Path(__file__).resolve().parent.parent

# `](target)` or `](target "title")`: the end of a link or an image.
INLINE_LINK = re.compile(r"\]\(\s*<?([^)\s>]+)>?(?:\s+\"[^\"]*\")?\s*\)")
# `[name]: target`: a link defined on a line of its own.
LINK_DEFINITION = re.compile(r"^\s{0,3}\[[^\]]+\]:\s*<?(\S+?)>?(?:\s|$)")
CODE_SPAN = re.compile(r"`[^`]*`")
FENCE = re.compile(r"^\s*(```|~~~)")
HEADING = re.compile(r"^#{1,6}\s+(.*?)\s*#*\s*$")
LINE_ANCHOR = re.compile(r"^L\d+(-L\d+)?$")


def tracked_markdown() -> list[pathlib.Path]:
    """Every Markdown file in git that is also on disk."""
    listed = subprocess.run(
        ["git", "ls-files", "-z", "--", "*.md"],
        cwd=ROOT, check=True, capture_output=True, text=True,
    ).stdout
    files = [ROOT / name for name in listed.split("\0") if name]
    return [f for f in files if f.is_file()]


def repository_url() -> str:
    """Where this repository is on GitHub: the wiki's settings already say."""
    with open(ROOT / "zensical.toml", "rb") as f:
        return tomllib.load(f)["project"]["repo_url"].rstrip("/")


def prose_lines(path: pathlib.Path) -> list[tuple[int, str]]:
    """The file's lines with their numbers, without code blocks and `code spans`."""
    lines = []
    in_code_block = False
    for number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), start=1):
        if FENCE.match(line):
            in_code_block = not in_code_block
            continue
        if not in_code_block:
            lines.append((number, line))
    return lines


def github_anchor(heading: str) -> str:
    """The anchor GitHub gives a heading: lower case, punctuation dropped, spaces to hyphens."""
    text = re.sub(r"\[([^\]]*)\]\([^)]*\)", r"\1", heading)  # a link in a heading: its text
    text = text.replace("`", "").replace("*", "")
    text = re.sub(r"[^\w\- ]", "", text.strip().lower())
    return text.replace(" ", "-")


def heading_anchors(path: pathlib.Path) -> set[str]:
    """The anchors of every heading in a Markdown file, as GitHub makes them."""
    anchors: set[str] = set()
    for _, line in prose_lines(path):
        match = HEADING.match(line)
        if not match:
            continue
        anchor = github_anchor(match.group(1))
        # A second heading with the same words gets "-1", a third "-2".
        unique, copy = anchor, 0
        while unique in anchors:
            copy += 1
            unique = f"{anchor}-{copy}"
        anchors.add(unique)
    return anchors


def check_target(target: pathlib.Path, anchor: str) -> str | None:
    """What is wrong with a link to `target` (and `anchor`, if it names one), or None."""
    if not target.exists():
        return "no such file or folder"
    if not anchor or LINE_ANCHOR.match(anchor):
        return None
    if target.is_dir():
        target = target / "README.md"
        if not target.is_file():
            return None
    if target.suffix != ".md":
        return None
    if anchor == "readme" and target.name == "README.md":
        return None  # GitHub's own anchor for a folder's README
    if anchor.lower() not in heading_anchors(target):
        return f"no heading '#{anchor}' in {target.relative_to(ROOT)}"
    return None


def inside_repository(path: pathlib.Path) -> bool:
    return path == ROOT or ROOT in path.parents


def problems_in(path: pathlib.Path, repo_url: str) -> tuple[int, list[str]]:
    """How many links were checked in one file, and what is wrong with them."""
    own_link = re.compile(re.escape(repo_url) + r"(?![\w.-])([^\s)>\]\"'`]*)")
    in_wiki = (ROOT / "docs") in path.parents
    checked = 0
    problems = []

    def report(number: int, link: str, problem: str | None) -> None:
        nonlocal checked
        checked += 1
        if problem:
            problems.append(f"{path.relative_to(ROOT)}:{number}: broken link '{link}': {problem}")

    for number, line in prose_lines(path):
        # Links to this repository on GitHub, wherever they are on the line.
        for match in own_link.finditer(line):
            rest, _, anchor = match.group(1).partition("#")
            parts = rest.strip("/").split("/", 2)
            if parts == [""]:
                report(number, match.group(0), check_target(ROOT, anchor))
            elif parts[0] in ("blob", "tree") and len(parts) == 3 and parts[1] == "main":
                target = (ROOT / parts[2]).resolve()
                if inside_repository(target):
                    report(number, match.group(0), check_target(target, anchor))
            # Anything else (issues, releases, another branch) isn't a file here.

        # Relative links. The wiki's build checks the wiki's own.
        if in_wiki:
            continue
        without_code = CODE_SPAN.sub("", line)
        links = INLINE_LINK.findall(without_code) + LINK_DEFINITION.findall(without_code)
        for link in links:
            if re.match(r"[a-zA-Z][a-zA-Z0-9+.-]*:", link):
                continue  # http:, https:, mailto: and the like
            file_part, _, anchor = link.partition("#")
            target = (path.parent / file_part).resolve() if file_part else path
            if not inside_repository(target):
                report(number, link, "points outside the repository")
            else:
                report(number, link, check_target(target, anchor))
    return checked, problems


def main() -> int:
    repo_url = repository_url()
    checked = 0
    problems: list[str] = []
    for path in tracked_markdown():
        count, found = problems_in(path, repo_url)
        checked += count
        problems += found
    for problem in problems:
        print(problem, file=sys.stderr)
    if problems:
        print(f"{len(problems)} of {checked} links are broken.", file=sys.stderr)
        return 1
    print(f"{checked} links checked: all point at something.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
