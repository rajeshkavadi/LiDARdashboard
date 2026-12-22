#!/usr/bin/env bash
# Machine profiles: the single place where hardware-specific settings live.
#
# Source this file (do not execute it):
#   source scripts/machine_profile.sh
#   machine_profile_apply "$HERE" "$REQUESTED_PROFILE"
#
# A profile is a KEY=VALUE file in scripts/profiles/<name>.env.  The loader is
# the same restricted parser used for ~/.config/lidar_dashboard.env
# (scripts/lidar_env.sh): only whitelisted keys, no shell code, and values
# already present in the environment always win over the file.
#
# Profile selection, highest priority first:
#   1. an explicit --nano / --laptop / --profile=<name> argument
#   2. $LIDAR_PROFILE (set by a parent script; inherited by child scripts)
#   3. "auto": aarch64/arm64 -> nano, anything else -> laptop
#
# "auto" is what keeps a bare `./scripts/start_all.sh` on the Jetson from
# silently using laptop settings (and vice versa): the platform decides, and
# the chosen profile is printed at startup and exported to every child.

# shellcheck source=scripts/lidar_env.sh
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/lidar_env.sh"

machine_profile_dir() {
  printf '%s\n' "${1%/}/scripts/profiles"
}

machine_profile_file() {
  printf '%s\n' "$(machine_profile_dir "$1")/${2}.env"
}

# laptop|nano|auto
machine_profile_known() {
  case "$1" in
    laptop|nano|auto) return 0 ;;
    *) return 1 ;;
  esac
}

# Map the platform to a concrete profile name.
machine_profile_detect() {
  case "$(uname -m 2>/dev/null)" in
    aarch64|arm64) printf 'nano\n' ;;
    *)             printf 'laptop\n' ;;
  esac
}

# Resolve + load a profile.  Sets LIDAR_PROFILE, MACHINE_PROFILE_FILE,
# MACHINE_PROFILE_KEYS (keys taken from the file) and MACHINE_PROFILE_KEPT
# (keys left alone because the environment already set them).  Returns 1 with
# a message on stderr for an unknown/missing profile.
machine_profile_apply() {
  local repo_root="$1" requested="${2:-}" name file
  name="${requested:-${LIDAR_PROFILE:-auto}}"

  if ! machine_profile_known "$name"; then
    echo "[profile] ERROR: unknown profile '$name' (use laptop, nano or auto)" >&2
    echo "[profile]        files live in $(machine_profile_dir "$repo_root")" >&2
    return 1
  fi
  if [ "$name" = "auto" ]; then
    name="$(machine_profile_detect)"
  fi

  file="$(machine_profile_file "$repo_root" "$name")"
  if [ ! -f "$file" ]; then
    echo "[profile] ERROR: profile file not found: $file" >&2
    return 1
  fi

  LIDAR_PROFILE="$name"
  export LIDAR_PROFILE
  LIDAR_PROFILE_SOURCE="$requested"
  [ -n "$LIDAR_PROFILE_SOURCE" ] || LIDAR_PROFILE_SOURCE="${LIDAR_PROFILE_SOURCE:-auto}"

  if ! lidar_env_apply_file "$file"; then
    echo "[profile] ERROR: could not read $file" >&2
    return 1
  fi
  MACHINE_PROFILE_FILE="$file"
  MACHINE_PROFILE_KEYS="$LIDAR_ENV_APPLIED"
  MACHINE_PROFILE_KEPT="$LIDAR_ENV_SKIPPED"
  export MACHINE_PROFILE_FILE MACHINE_PROFILE_KEYS

  if [ -n "$MACHINE_PROFILE_KEYS" ]; then
    echo "[profile] $name ($file): $MACHINE_PROFILE_KEYS"
  else
    echo "[profile] $name ($file): no new keys"
  fi
  if [ -n "$MACHINE_PROFILE_KEPT" ]; then
    echo "[profile] $name: kept from environment: $MACHINE_PROFILE_KEPT"
  fi

  # Safety net: an ARM host that ended up with the laptop profile would use
  # laptop assumptions (no pinned workspace, auto-detected Livox port).  Do
  # not switch it silently -- say so and point at the fix.
  if [ "$name" = "laptop" ] && [ "$(machine_profile_detect)" = "nano" ]; then
    echo "[profile] WARNING this is an ARMv8 host but the laptop profile is selected." >&2
    echo "[profile]         Run with --nano (or LIDAR_PROFILE=nano) on the Jetson." >&2
  fi
  return 0
}

# One-line summary for the startup banner.
machine_profile_summary() {
  if [ -n "${LIDAR_PROFILE:-}" ]; then
    printf '%s (%s)' "$LIDAR_PROFILE" "${MACHINE_PROFILE_FILE:-no file}"
  else
    printf 'not loaded'
  fi
}

# Pick the Python 3 interpreter for the dashboard / DSM worker.  Uses the
# profile's LIDAR_PYTHON3 when it is usable, otherwise system python3.
# Prints the interpreter path; returns 1 (with a message) when neither can
# import the web app's dependencies.
lidar_python3() {
  local py="${LIDAR_PYTHON3:-python3}" hint
  if [ -x "$py" ]; then
    printf '%s\n' "$py"
    return 0
  fi
  if command -v "$py" >/dev/null 2>&1; then
    printf '%s\n' "$py"
    return 0
  fi
  hint="(LIDAR_PYTHON3=${LIDAR_PYTHON3:-<unset>} is not executable)"
  if command -v python3 >/dev/null 2>&1; then
    echo "[python] WARNING $hint; falling back to python3" >&2
    printf 'python3\n'
    return 0
  fi
  echo "[python] ERROR no Python 3 interpreter found $hint" >&2
  return 1
}
