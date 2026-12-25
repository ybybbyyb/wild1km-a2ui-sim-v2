#!/usr/bin/env bash
set -euo pipefail
reject() { printf '[GATEKEEPER] %s\n' "$*" >&2; exit 2; }
[[ -n ${1:-} ]] || reject 'Usage: bash scripts/gatekeeper.sh "<allowed_path_regex>" [tests...]'
allow=$1
shift
root=$(git rev-parse --show-toplevel)
cd "$root"
clean_tree() {
  local dirty
  dirty=$(git status --porcelain=v1 --untracked-files=all --ignore-submodules=none)
  [[ -z $dirty ]] || reject "Dirty worktree. Commit or clean these paths first:
$dirty"
}
clean_tree
if [[ '' =~ $allow ]]; then :; else
  [[ $? -eq 1 ]] || reject 'Invalid allowlist regex'
fi
base=$(git rev-parse --verify 'refs/heads/main^{commit}')
tip=$(git rev-parse --verify HEAD)
tmp=$(mktemp -d /tmp/a2ui-gate.XXXXXXXX)
trap 'rm -rf -- "$tmp"' EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
# Check both sides of renames, including paths containing whitespace/newlines.
git diff --no-renames --name-only -z "$base...$tip" -- > "$tmp/paths"
while IFS= read -r -d '' path; do
  [[ $path =~ $allow ]] || reject "Out of scope: $(printf '%q' "$path")"
  case "$path" in
    *.json|*.glb|*.bin|*.mp4|*.mov|*.apk|*.app/*)
      if git cat-file -e "$tip:$path" 2>/dev/null; then
        bytes=$(git cat-file -s "$tip:$path")
        (( bytes <= 512000 )) || reject "Use Evidence Vault for large artifacts: $path"
      fi ;;
  esac
done < "$tmp/paths"
export A2UI_DIST_DIR="$tmp/dist"
# The current project has one tsconfig. Keep both caches and output off the slot.
node -e 'const fs=require("node:fs");fs.writeFileSync(process.argv[1],JSON.stringify({extends:process.cwd()+"/tsconfig.json",compilerOptions:{tsBuildInfoFile:"./gate.tsbuildinfo"}}))' "$tmp/tsconfig.json"
./node_modules/.bin/tsc -b "$tmp/tsconfig.json"
./node_modules/.bin/vite build --outDir "$A2UI_DIST_DIR"
for test_script in "$@"; do
  if [[ -f $test_script ]]; then
    case "$test_script" in
      *.mjs|*.js|*.cjs) node -- "$test_script" ;;
      *.ts) npx --no-install tsx "$test_script" ;;
      *.py) python3 -- "$test_script" ;;
      *.sh) bash -- "$test_script" ;;
      *) if [[ -x $test_script ]]; then
           case "$test_script" in /*) "$test_script" ;; *) "./$test_script" ;; esac
         else bash -- "$test_script"; fi ;;
    esac
  else
    bash -e -o pipefail -c "$test_script"
  fi
done
clean_tree
[[ $(git rev-parse HEAD) == "$tip" && $(git rev-parse refs/heads/main) == "$base" ]] || reject 'Git refs changed during verification'
git diff --stat "$base...$tip" --
