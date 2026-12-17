#!/usr/bin/env bash
# Works out the next release version from the commit messages since the last release, which
# follow Conventional Commits (https://www.conventionalcommits.org):
#
#   feat!: ... / fix!: ... / "BREAKING CHANGE:" in the body   -> major (2.0.0)
#   feat: ...                                                   -> minor (1.3.0)
#   fix:, perf:, refactor:, revert:, or no type at all          -> patch (1.2.1)
#   docs:, ci:, chore:, test:, style:, build:                   -> no release
#
# Releases are the tags vX.Y.Z. Without one yet, the first release is 1.0.0.
#
# Usage: next-version.sh NOTES_FILE
# Prints "version=X.Y.Z" and "release=true|false" (for $GITHUB_OUTPUT) and writes the release
# notes, grouped by kind of change, to NOTES_FILE.

set -euo pipefail

notes_file=$1

# A re-run for a commit that already is a release keeps its version.
here=$(git tag --points-at HEAD | grep -E '^v[0-9]+\.[0-9]+\.[0-9]+$' | head -n 1 || true)
if [ -n "$here" ]; then
    : > "$notes_file"
    echo "version=${here#v}"
    echo "release=true"
    exit 0
fi

last=$(git tag --list 'v*' --sort=-v:refname | grep -E '^v[0-9]+\.[0-9]+\.[0-9]+$' | head -n 1 || true)
# Without a release yet, the first one covers the whole history.
range=${last:+$last..HEAD}
range=${range:-HEAD}

bump=0 # 0 none, 1 patch, 2 minor, 3 major
breaking=() features=() fixes=() other=()
while IFS= read -r -d $'\x1e' commit; do
    commit=${commit#$'\n'}
    [ -z "$commit" ] && continue
    subject=${commit%%$'\n'*}
    body=${commit#"$subject"}
    if [[ $subject =~ ^([a-zA-Z]+)(\([^\)]*\))?(!)?:[[:space:]]*(.*)$ ]]; then
        type=${BASH_REMATCH[1],,}
        bang=${BASH_REMATCH[3]}
        text=${BASH_REMATCH[4]}
    else
        type=""
        bang=""
        text=$subject
    fi
    text="${text^}"

    level=1
    case $type in
        feat) level=2 ;;
        docs | ci | chore | test | style | build) level=0 ;;
    esac
    if [ -n "$bang" ] || grep -qE '^[[:space:]]*BREAKING[ -]CHANGE:' <<< "$body"; then
        level=3
    fi
    ((level > bump)) && bump=$level

    if ((level == 3)); then
        breaking+=("$text")
        continue
    fi
    # Docs, CI and the like change nothing in the app; they stay out of the notes.
    ((level == 0)) && continue
    case $type in
        feat) features+=("$text") ;;
        fix) fixes+=("$text") ;;
        *) other+=("$text") ;;
    esac
done < <(git log --no-merges --format='%B%x1e' $range)

if [ -z "$last" ]; then
    version=1.0.0
    release=true
else
    IFS=. read -r major minor patch <<< "${last#v}"
    case $bump in
        3) version="$((major + 1)).0.0" ;;
        2) version="$major.$((minor + 1)).0" ;;
        1) version="$major.$minor.$((patch + 1))" ;;
        0) version="$major.$minor.$patch" ;;
    esac
    release=$([ "$bump" -gt 0 ] && echo true || echo false)
fi

section() {
    local title=$1
    shift
    [ $# -eq 0 ] && return
    printf '### %s\n\n' "$title"
    printf -- '- %s\n' "$@"
    printf '\n'
}
{
    section "Breaking changes" "${breaking[@]}"
    section "Features" "${features[@]}"
    section "Fixes" "${fixes[@]}"
    section "Other changes" "${other[@]}"
} > "$notes_file"

echo "version=$version"
echo "release=$release"
