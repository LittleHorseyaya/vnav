#!/usr/bin/env bash
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
selection=${1:-}
scratch=$(mktemp -d)
trap 'rm -rf -- "$scratch"' EXIT

found=0
while IFS='|' read -r directory repo commit archive; do
    [[ -n "$directory" && "$directory" != \#* ]] || continue
    [[ -z "$selection" || "$selection" == "$directory" ]] || continue
    found=1
    checkout="$scratch/$directory"
    git init --quiet "$checkout"
    git -C "$checkout" -c core.autocrlf=false fetch --quiet --depth 1 \
        "https://github.com/$repo.git" "$commit"
    actual=$(git -C "$checkout" rev-parse 'FETCH_HEAD^{commit}')
    [[ "$actual" == "$commit" ]] || { echo "Wrong commit for $directory" >&2; exit 1; }
    temp_archive="$scratch/$directory.tar.gz"
    git -C "$checkout" -c core.autocrlf=false archive --format=tar.gz \
        --prefix="$directory/" --output="$temp_archive" "$actual"
    mkdir -p -- "$(dirname -- "$root/$archive")"
    mv -- "$temp_archive" "$root/$archive"
    printf '%s %s %s\n' "$directory" "$actual" "$archive"
done < "$root/sources.lock"
[[ "$found" -eq 1 ]] || { echo "Unknown source: $selection" >&2; exit 2; }
