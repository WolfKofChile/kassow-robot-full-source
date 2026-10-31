#!/usr/bin/env bash
# Attach the prepared Git history (kr810_history.bundle) to this project folder.
#
# Result:
#   main                   = baseline snapshot of the lab machine (2026-10-31)
#   feature/roadmap-phases = roadmap phases 0-4 (checked out; matches the files
#                            already present in this folder)
#
# The script only touches .git/. It never modifies, deletes or resets working
# files, and it refuses to run if a Git repository already exists here.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
BUNDLE="${1:-$ROOT/kr810_history.bundle}"
BRANCH="feature/roadmap-phases"

if [ -e .git ]; then
    echo "A Git repository already exists in $ROOT; nothing done." >&2
    exit 1
fi
if [ ! -f "$BUNDLE" ]; then
    echo "Bundle not found: $BUNDLE" >&2
    exit 1
fi

git bundle verify "$BUNDLE" >/dev/null
git init -q -b main
git fetch -q "$BUNDLE" "main:main" "$BRANCH:$BRANCH"
git symbolic-ref HEAD "refs/heads/$BRANCH"
# Build the index from the checked-out branch without touching working files.
git reset -q --mixed "$BRANCH"

echo "Git history attached. Branches:"
git branch -vv
echo
echo "Working tree status (should be empty apart from ignored runtime files):"
git status --short
echo
echo "You can now delete $BUNDLE."
