#!/usr/bin/env bash
# Load the machine-local dashboard settings file.
#
# Source this file (do not execute it):
#   source scripts/lidar_env.sh
#   lidar_env_load
#
# File: $LIDAR_ENV_FILE, default ~/.config/lidar_dashboard.env
#
# The file pins machine-specific values that must not live in the repository
# (different machines have the FAST-LIO2 workspace in different places):
#
#   FASTLIO_WS=/home/<user>/pdal_dem/fastlio_ws
#
# Rules:
#   * Only KEY=VALUE lines are read; blank lines and #comments are ignored.
#     `export KEY=VALUE` is accepted too.  No shell code is ever evaluated.
#   * Only keys in $lidar_env_keys are honoured, so a stray line cannot change
#     an unrelated variable.
#   * A variable that is already set in the calling environment wins; the file
#     only fills in what is unset.  Command line / shell always overrides.
#   * ~ and ~/ prefixes are expanded to $HOME.
#   * A missing file is not an error.
#
# Nothing secret belongs in this file: it is read by shell scripts and is not
# protected.  API tokens and passwords do not go here.

# Keys the file may set.  Keep this list in sync with README "Runtime
# configuration".
lidar_env_keys() {
  printf '%s\n' \
    ALLOW_BUILTIN_LIVE ALLOW_DEBUG_BUILD DESKEW FASTLIO_WS IMU_TOPIC \
    LIDAR_PYTHON3 LIDAR_TOPIC LIVOX_HOST_CIDR LIVOX_HOST_IP LIVOX_IFACE \
    LIVOX_IP LIVOX_NM_UNMANAGE LIVOX_READY_TIMEOUT LIVOX_WS \
    LIVOX_WS_SETUP LOOP_CLOSURE SLAM_BACKEND
}

# Print the file that would be loaded.
lidar_env_file() {
  printf '%s\n' "${LIDAR_ENV_FILE:-${HOME:-}/.config/lidar_dashboard.env}"
}

# Trim leading/trailing blanks from $1 into the variable named by $2.
_lidar_env_trim() {
  local value="$1"
  value="${value#"${value%%[![:space:]]*}"}"
  value="${value%"${value##*[![:space:]]}"}"
  printf -v "$2" '%s' "$value"
}

# Apply the KEY=VALUE lines of an arbitrary file (used for the machine
# profiles in scripts/profiles/ as well as the user file).  Sets
# LIDAR_ENV_APPLIED (space separated keys taken from the file) and
# LIDAR_ENV_SKIPPED (whitelisted keys already set in the environment).
# Returns 1 when the file does not exist (not an error for the user file).
lidar_env_apply_file() {
  local file="$1" line key value known applied="" skipped=""
  LIDAR_ENV_APPLIED=""
  LIDAR_ENV_SKIPPED=""
  [ -n "$file" ] && [ -f "$file" ] || return 1

  while IFS= read -r line || [ -n "$line" ]; do
    line="${line%$'\r'}"
    case "$line" in
      ''|'#'*) continue ;;
    esac
    # Tolerate indentation and a leading "export ".
    _lidar_env_trim "$line" line
    case "$line" in
      export[[:space:]]*) line="${line#export}"; _lidar_env_trim "$line" line ;;
    esac
    case "$line" in
      *=*) ;;
      *) continue ;;
    esac
    key="${line%%=*}"
    value="${line#*=}"
    _lidar_env_trim "$key" key
    # Strip one pair of matching quotes around the value.
    case "$value" in
      \"*\") value="${value#\"}"; value="${value%\"}" ;;
      \'*\') value="${value#\'}"; value="${value%\'}" ;;
    esac

    known=0
    while IFS= read -r _allowed; do
      [ "$key" = "$_allowed" ] && known=1 && break
    done <<EOF
$(lidar_env_keys)
EOF
    unset _allowed
    [ "$known" = 1 ] || continue

    case "$value" in
      '~') value="${HOME:-~}" ;;
      '~/'*) value="${HOME%/}/${value#\~/}" ;;
    esac

    # The calling environment wins over the file.  "Set but empty" counts as
    # set on purpose: an explicit `FASTLIO_WS=` must be an error, not a silent
    # invitation for the file to fill the value in (that would run a workspace
    # the operator did not ask for).
    if [ -n "${!key+set}" ]; then
      skipped="$skipped $key"
      continue
    fi
    export "$key=$value"
    applied="$applied $key"
  done <"$file"

  LIDAR_ENV_APPLIED="${applied# }"
  LIDAR_ENV_SKIPPED="${skipped# }"
  return 0
}

# Load the user file.  Sets LIDAR_ENV_LOADED_FILE (the path when it was read or
# empty), LIDAR_ENV_LOADED_KEYS (space separated keys taken from the file) and
# LIDAR_ENV_SKIPPED_KEYS (known keys already set in the environment).
lidar_env_load() {
  local file
  file="$(lidar_env_file)"
  LIDAR_ENV_LOADED_FILE=""
  LIDAR_ENV_LOADED_KEYS=""
  LIDAR_ENV_SKIPPED_KEYS=""
  lidar_env_apply_file "$file" || return 0
  LIDAR_ENV_LOADED_FILE="$file"
  LIDAR_ENV_LOADED_KEYS="$LIDAR_ENV_APPLIED"
  LIDAR_ENV_SKIPPED_KEYS="$LIDAR_ENV_SKIPPED"
  return 0
}

# One-line human summary, e.g.
#   "~/.config/lidar_dashboard.env (FASTLIO_WS)"
lidar_env_summary() {
  if [ -n "${LIDAR_ENV_LOADED_FILE:-}" ]; then
    printf '%s' "$LIDAR_ENV_LOADED_FILE"
    if [ -n "${LIDAR_ENV_LOADED_KEYS:-}" ]; then
      printf ' (%s)' "$LIDAR_ENV_LOADED_KEYS"
    else
      printf ' (no new keys)'
    fi
  else
    printf 'none (%s not found)' "$(lidar_env_file)"
  fi
}
