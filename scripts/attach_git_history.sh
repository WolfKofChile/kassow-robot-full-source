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

git init -q -b main
if ! git bundle verify "$BUNDLE" >/dev/null 2>&1; then
    rm -rf .git
    echo "Bundle verification failed: $BUNDLE" >&2
    exit 1
fi
# Fetch into temporary refs (fetching into the unborn current branch is refused).
git fetch -q "$BUNDLE" "refs/heads/*:refs/bundle/*"
git update-ref refs/heads/main refs/bundle/main
git update-ref "refs/heads/$BRANCH" "refs/bundle/$BRANCH"
for ref in $(git for-each-ref --format='%(refname)' refs/bundle/); do
    git update-ref -d "$ref"
done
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
