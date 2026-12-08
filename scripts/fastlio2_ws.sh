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
#   4. $HOME/mx_ws                  the Nano's working FAST-LIO2 build
#   5. $HOME/ws_livox               backup (Nano's Livox driver workspace)
#   6. any other catkin workspace under $HOME that already has a built
#      fast_lio/fastlio_mapping, found with a shallow search (depth 6), so a
#      build living somewhere else (e.g. ~/pdal_dem/fastlio_ws) is picked up
#      without setting FASTLIO_WS by hand.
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
            "${repo_root%/}/slam_ws" "${HOME:-$repo_root}/mx_ws" \
            "${HOME:-$repo_root}/ws_livox"; do
    [ -n "$ws" ] || continue
    ws="$(fastlio2_expand_home "$ws")"
    ws="${ws%/}"
    case "$seen" in
      *" $ws "*) continue ;;
    esac
    seen="$seen$ws "
    printf '%s\n' "$ws"
  done

  while IFS= read -r ws; do
    [ -n "$ws" ] || continue
    case "$seen" in
      *" $ws "*) continue ;;
    esac
    seen="$seen$ws "
    printf '%s\n' "$ws"
  done < <(fastlio2_discover_workspaces)
}

# Find catkin workspaces anywhere shallowly under $HOME that already contain a
# built FAST-LIO2 node.  The known locations above are tried first; this makes
# the resolver independent of where a workspace actually lives (the build on
# this PC is ~/pdal_dem/fastlio_ws, the Nano's is ~/mx_ws).
fastlio2_discover_workspaces() {
  local home="${HOME:-}"
  [ -n "$home" ] && [ -d "$home" ] || return 0
  find "$home" -maxdepth 6 \
    \( -name .git -o -name .cache -o -name node_modules -o -name snap \) \
    -prune -o \
    -path '*/devel/lib/fast_lio/fastlio_mapping' -type f -print 2>/dev/null \
    | sed 's#/devel/lib/fast_lio/fastlio_mapping$##' \
    | LC_ALL=C sort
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

# Print the Livox message package the FAST-LIO2 build was compiled against.
# Upstream FAST_LIO uses livox_ros_driver (v1) while some Nano builds are
# patched for livox_ros_driver2. The message classes differ, so the converter
# has to publish the exact type the selected binary subscribes to.
fastlio2_msg_package() {
  local ws bin
  ws="$(fastlio2_expand_home "${1:-}")"
  ws="${ws%/}"
  bin="$ws/devel/lib/fast_lio/fastlio_mapping"

  # The message type name is embedded in the binary. Prefer it over the source
  # tree so binary-only workspaces are handled too.
  if [ -n "$ws" ] && [ -f "$bin" ] \
     && grep -aq 'livox_ros_driver2/CustomMsg' "$bin" 2>/dev/null; then
    printf '%s\n' livox_ros_driver2
    return 0
  fi
  if [ -n "$ws" ] && [ -d "$ws/src/FAST_LIO" ] \
     && grep -rqs 'livox_ros_driver2' \
          "$ws/src/FAST_LIO/package.xml" "$ws/src/FAST_LIO/CMakeLists.txt" 2>/dev/null; then
    printf '%s\n' livox_ros_driver2
    return 0
  fi
  printf '%s\n' livox_ros_driver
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
