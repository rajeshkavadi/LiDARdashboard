#!/usr/bin/env bash
# Locate a catkin workspace that has a built FAST-LIO2.
#
# Source this file (do not execute it):
#
#   source scripts/fastlio2_ws.sh
#   ws="$(fastlio2_find_workspace "$PWD")"
#
# Search order:
#   1. $FASTLIO_WS                  explicit override (a catkin workspace)
#   2. $LIVOX_WS                    Livox workspace override
#   3. <repo>/slam_ws               the build inside this checkout
#   4. $HOME/ws_livox               backup (the Nano keeps its build here)
#
# A workspace only counts when both the built node
# (devel/lib/fast_lio/fastlio_mapping) and devel/setup.bash exist, so an empty
# or source-only checkout does not hide a working backup.

fastlio2_expand_home() {
  case "$1" in
    "~") printf '%s\n' "${HOME:-$1}" ;;
    "~"/*) printf '%s\n' "${HOME:-~}/${1#\~/}" ;;
    *) printf '%s\n' "$1" ;;
  esac
}

# Print every workspace that will be checked, best candidate first.
fastlio2_workspace_candidates() {
  local repo_root="${1:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
  local ws seen=" "

  for ws in "${FASTLIO_WS:-}" "${LIVOX_WS:-}" \
            "${repo_root%/}/slam_ws" "${HOME:-$repo_root}/ws_livox"; do
    [ -n "$ws" ] || continue
    ws="$(fastlio2_expand_home "$ws")"
    ws="${ws%/}"
    case "$seen" in
      *" $ws "*) continue ;;
    esac
    seen="$seen$ws "
    printf '%s\n' "$ws"
  done
}

# True when <workspace> has a usable FAST-LIO2 build.
fastlio2_has_build() {
  local ws
  ws="$(fastlio2_expand_home "${1:-}")"
  ws="${ws%/}"
  [ -n "$ws" ] \
    && [ -x "$ws/devel/lib/fast_lio/fastlio_mapping" ] \
    && [ -f "$ws/devel/setup.bash" ]
}

# Print the first workspace with a usable FAST-LIO2 build. Returns 1 if none.
fastlio2_find_workspace() {
  local repo_root="${1:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
  local ws
  while IFS= read -r ws; do
    [ -n "$ws" ] || continue
    if fastlio2_has_build "$ws"; then
      printf '%s\n' "$ws"
      return 0
    fi
  done < <(fastlio2_workspace_candidates "$repo_root")
  return 1
}
