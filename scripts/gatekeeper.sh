#!/usr/bin/env bash
set -uo pipefail

if [ "$#" -lt 1 ] || [ -z "${1:-}" ]; then
  echo "Usage: bash scripts/gatekeeper.sh \"<allowed_path_regex>\" [test_scripts...]" >&2
  exit 2
fi

ALLOW_REGEX="$1"
shift

CHANGED_FILES="$(git diff --name-only main...HEAD)" || exit 1
if [ -n "$CHANGED_FILES" ]; then
  VIOLATIONS="$(printf '%s\n' "$CHANGED_FILES" | grep -Ev -- "$ALLOW_REGEX" || true)"
  if [ -n "$VIOLATIONS" ]; then
    echo "[GATEKEEPER] Out-of-scope modifications blocked (whitelist: $ALLOW_REGEX):" >&2
    printf '%s\n' "$VIOLATIONS" >&2
    exit 2
  fi
fi

npm run build || exit 1

for test_script in "$@"; do
  if [ -f "$test_script" ]; then
    case "$test_script" in
      *.mjs|*.js|*.cjs) node "$test_script" || exit 1 ;;
      *.ts) npx tsx "$test_script" || exit 1 ;;
      *.py) python3 "$test_script" || exit 1 ;;
      *.sh) bash "$test_script" || exit 1 ;;
      *)
        if [ -x "$test_script" ]; then
          "$test_script" || exit 1
        else
          bash "$test_script" || exit 1
        fi
        ;;
    esac
  else
    bash -c "$test_script" || exit 1
  fi
done

git diff --stat main...HEAD
