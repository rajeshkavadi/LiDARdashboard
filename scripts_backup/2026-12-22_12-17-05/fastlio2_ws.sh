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

# ---------------------------------------------------------------------------
# Strict resolution for the validated (live/mapping) path
# ---------------------------------------------------------------------------
# An explicitly configured workspace is authoritative: it is either used or the
# run stops.  Silently falling through to discovery when FASTLIO_WS is wrong
# would run a *different* binary than the operator asked for, which is exactly
# the class of problem this resolver exists to prevent.
#
# Sets FASTLIO_RESOLVED_WS, FASTLIO_RESOLVED_SOURCE (FASTLIO_WS, LIVOX_WS or
# auto) and FASTLIO_RESOLVE_ERROR, and returns 1 on failure.
fastlio2_resolve() {
  local repo_root="${1:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
  local ws src
  FASTLIO_RESOLVED_WS=""
  FASTLIO_RESOLVED_SOURCE=""
  FASTLIO_RESOLVE_ERROR=""

  for src in FASTLIO_WS LIVOX_WS; do
    [ -n "${!src+set}" ] || continue
    ws="${!src}"
    if [ -z "$ws" ]; then
      FASTLIO_RESOLVE_ERROR="$src is set but empty; unset it to use automatic discovery, or point it at a catkin workspace"
      return 1
    fi
    ws="$(fastlio2_expand_home "$ws")"
    ws="${ws%/}"
    if [ ! -d "$ws" ]; then
      FASTLIO_RESOLVE_ERROR="$src=$ws does not exist"
      return 1
    fi
    if [ ! -x "$ws/devel/lib/fast_lio/fastlio_mapping" ]; then
      FASTLIO_RESOLVE_ERROR="$src=$ws has no executable devel/lib/fast_lio/fastlio_mapping (build it: cd $ws && source /opt/ros/melodic/setup.bash && catkin_make && source devel/setup.bash)"
      return 1
    fi
    if [ ! -f "$ws/devel/setup.bash" ]; then
      FASTLIO_RESOLVE_ERROR="$src=$ws has no devel/setup.bash (unfinished build)"
      return 1
    fi
    FASTLIO_RESOLVED_WS="$ws"
    FASTLIO_RESOLVED_SOURCE="$src"
    return 0
  done

  if ws="$(fastlio2_find_workspace "$repo_root")"; then
    FASTLIO_RESOLVED_WS="$ws"
    FASTLIO_RESOLVED_SOURCE="auto"
    return 0
  fi
  FASTLIO_RESOLVE_ERROR="no FAST-LIO2 build found in any checked workspace"
  return 1
}

# ---------------------------------------------------------------------------
# Build configuration (Release vs Debug)
# ---------------------------------------------------------------------------
# The cache is *not* authoritative here: upstream FAST_LIO calls
# SET(CMAKE_BUILD_TYPE "Debug") unconditionally, which shadows the cache value
# while the effective compiler flags are what the binary was actually built
# with.  The effective flags in build/<pkg>/CMakeFiles/<target>.dir/flags.make
# are the ground truth.
fastlio2_flags_file() {
  local ws="${1%/}" f
  for f in "$ws/build/FAST_LIO/CMakeFiles/fastlio_mapping.dir/flags.make" \
           "$ws/build/fast_lio/CMakeFiles/fastlio_mapping.dir/flags.make"; do
    if [ -f "$f" ]; then
      printf '%s\n' "$f"
      return 0
    fi
  done
  f=$(find "$ws/build" -maxdepth 4 -type f -name flags.make \
        -path '*fastlio_mapping.dir*' 2>/dev/null | head -n 1)
  [ -n "$f" ] && printf '%s\n' "$f"
}

# release | debug | unverified, from the effective compile flags.
#
# release  : -DNDEBUG present (asserts off), i.e. a real Release build.
# debug    : -g (debug info) without -DNDEBUG.
# unverified: neither, e.g. the upstream hardcoded Debug config on a machine
#             where -O3 from CMAKE_CXX_FLAGS lands but -g0/-O2 overwrite it.
#             Not provably Release, so the validated path refuses it.
fastlio2_build_type() {
  local ws="${1%/}" flags="" tok
  local f debug=0
  f="$(fastlio2_flags_file "$ws")"
  [ -n "$f" ] && flags=$(sed -n 's/^CXX_FLAGS *= *//p' "$f" | head -n 1)
  if [ -z "$flags" ]; then
    printf 'unverified\n'
    return 0
  fi
  case " $flags " in
    *" -DNDEBUG "*) printf 'release\n'; return 0 ;;
  esac
  for tok in $flags; do
    case "$tok" in
      -g0|-g0\ *|-gsplit-dwarf) ;;          # explicitly no debug info
      -g|-g[1-9]|-ggdb*|-gdwarf*) debug=1 ;;
    esac
  done
  if [ "$debug" = 1 ]; then
    printf 'debug\n'
  else
    printf 'unverified\n'
  fi
}

# guarded | hardcoded-debug | missing
fastlio2_source_cmake_state() {
  local ws="${1%/}" cmake="${1%/}/src/FAST_LIO/CMakeLists.txt"
  [ -f "$cmake" ] || { printf 'missing\n'; return 0; }
  if grep -Eqi '^[[:space:]]*if[[:space:]]*\([[:space:]]*not[[:space:]]+CMAKE_BUILD_TYPE' "$cmake"; then
    printf 'guarded\n'
    return 0
  fi
  if grep -Eqi '^[[:space:]]*SET[[:space:]]*\([[:space:]]*CMAKE_BUILD_TYPE[[:space:]]+"?Debug' "$cmake"; then
    printf 'hardcoded-debug\n'
    return 0
  fi
  printf 'other\n'
}

# key=value lines describing the build; used by --check and the startup log.
fastlio2_build_report() {
  local ws="${1%/}" cache="${1%/}/build/CMakeCache.txt" flags_file bin
  bin="$ws/devel/lib/fast_lio/fastlio_mapping"
  flags_file="$(fastlio2_flags_file "$ws")"
  printf 'workspace=%s\n' "$ws"
  printf 'binary=%s\n' "$bin"
  printf 'binary_mtime=%s\n' "$(date -r "$bin" '+%Y-%m-%d %H:%M' 2>/dev/null || echo unknown)"
  printf 'build_type=%s\n' "$(fastlio2_build_type "$ws")"
  printf 'cache_build_type=%s\n' \
    "$(sed -n 's/^CMAKE_BUILD_TYPE:STRING=//p' "$cache" 2>/dev/null | head -n 1)"
  printf 'flags_file=%s\n' "${flags_file:-none}"
  printf 'ndebug=%s\n' \
    "$(sed -n 's/^CXX_FLAGS *= *//p' "$flags_file" 2>/dev/null | grep -q -- -DNDEBUG && echo yes || echo no)"
  printf 'source_cmake=%s\n' "$(fastlio2_source_cmake_state "$ws")"
  printf 'msg_package=%s\n' "$(fastlio2_msg_package "$ws")"
}
