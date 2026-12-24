#!/usr/bin/env bash
# Checks that a tag may be released. The release workflow runs this before it builds anything,
# because what it builds is the only firmware that goes on a quad with its propellers on
# (CONTRIBUTING.md, Safety). Three things must hold:
#
#   1. The tag is v<version>, where <version> is what the tagged code calls itself: the
#      project's VERSION in CMakeLists.txt, which the firmware reports to the settings page.
#   2. The tagged commit is on main: it was merged, not pushed from the side.
#   3. CI passed on that commit: its "CI ok" check, the one main requires.
#
# Usage: scripts/check-release-tag.sh TAG
#
# Run it yourself before pushing a tag. Needs the tag and an up-to-date origin/main in this clone
# (git fetch origin), and gh, signed in, for the third.
set -euo pipefail

if [ $# -ne 1 ] || [ "${1#-}" != "$1" ]; then
    echo "usage: $0 TAG" >&2
    exit 2
fi
tag="$1"
cd "$(dirname "$0")/.."

fail() {
    echo "error: $1" >&2
    shift
    for line in "$@"; do
        echo "       $line" >&2
    done
    exit 1
}

commit="$(git rev-parse --verify --quiet "refs/tags/$tag^{commit}")" ||
    fail "there is no tag $tag in this clone."
short="${commit:0:10}"

# The version as the tagged commit has it, not as this folder happens to.
version="$(git show "$commit:CMakeLists.txt" |
    sed -n -e '/^  VERSION [0-9][0-9.]*$/{' -e 's/^  VERSION //p' -e 'q' -e '}')"
[ -n "$version" ] ||
    fail "couldn't find the project's VERSION in the CMakeLists.txt that $tag tags."
[ "$tag" = "v$version" ] ||
    fail "the tag is $tag, but the code it tags calls itself $version." \
        "The firmware would report $version to the settings page, whatever the release is called." \
        "Change VERSION in CMakeLists.txt in a pull request, then tag the commit that merges."

git rev-parse --verify --quiet refs/remotes/origin/main >/dev/null ||
    fail "this clone has no origin/main to compare with: git fetch origin."
git merge-base --is-ancestor "$commit" refs/remotes/origin/main ||
    fail "$tag is commit $short, which isn't on main." \
        "A release is built only from a commit that was merged."

repo="${GITHUB_REPOSITORY:-}"
if [ -z "$repo" ]; then
    repo="$(gh repo view --json nameWithOwner --jq .nameWithOwner)" ||
        fail "couldn't ask GitHub which repository this is. Is gh signed in?"
fi
# The newest "CI ok" check of the commit. Its conclusion is success, failure or cancelled, or
# nothing at all while CI still runs, or if it never ran.
conclusion="$(gh api "repos/$repo/commits/$commit/check-runs?check_name=CI%20ok" \
    --jq '[.check_runs[] | select(.app.slug == "github-actions")] | sort_by(.started_at) | last | .conclusion // "none"')" ||
    fail "couldn't ask GitHub how CI went on $short."
[ "$conclusion" = "success" ] ||
    fail "CI hasn't passed on $short: its \"CI ok\" check says \"$conclusion\"." \
        "Wait for it, or run it again, and release only once it has passed."

echo "$tag may be released: the code calls itself $version, commit $short is on main, and CI passed on it."
