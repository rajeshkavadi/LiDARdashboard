#!/usr/bin/env bash
# Start the Livox MID-360S driver for DIRECT (live) use.
#
# This is what `scripts/start_all.sh --live` runs. It
#   1. brings up the Ethernet interface and gives the host the address the
#      LiDAR sends its data to (10.77.77.5 by default),
#   2. writes a driver network config for the LiDAR's current address
#      (10.77.77.193 by default), and
#   3. launches livox_ros_driver2 with PointCloud2 output, so the dashboard's
#      normal bridge/SLAM/DEM chain reads /livox/lidar and /livox/imu directly.
#
# No bag is involved: the same components that consume a replay now consume the
# sensor stream.
#
# Usage:
#   scripts/start_live.sh
#   scripts/start_live.sh --dry-run
#   scripts/start_live.sh --lidar-ip 10.77.77.193 --host-ip 10.77.77.5/24
#   scripts/start_live.sh --iface enp0s31f6
#   scripts/start_live.sh --no-net          # network already configured
#   scripts/start_live.sh --nano            # Jetson Nano profile (eth0, 10.77.77.5)
#
# Environment:
#   LIDAR_PROFILE        laptop|nano|auto     (platform default: auto)
#   LIVOX_IP             LiDAR address             (default 10.77.77.193)
#   LIVOX_HOST_IP        host address on that LAN  (default 10.77.77.5)
#   LIVOX_HOST_CIDR      host address + prefix     (default $LIVOX_HOST_IP/24)
#   LIVOX_IFACE          Ethernet interface        (profile, else auto-detected)
#   LIVOX_WS_SETUP       livox_ros_driver2 setup.bash
#   LIVOX_LAUNCH         launch file name          (livox_mid360s_live.launch)
#   LIVOX_SETUP_NET      0 to skip IP/ping setup
#   LIVOX_START_DRIVER   0 to reuse a driver that is already running
#   LIVOX_CONFIG_TEMPLATE  JSON template to fill in
#   LIVOX_NM_UNMANAGE    1 to stop NetworkManager managing the LiDAR interface
#   LIVOX_READY_TIMEOUT  seconds to wait for the first /livox/lidar frame (25)
#   LIVOX_READY_CHECK    0 to disable that readiness report
#   LIVOX_XFER_FORMAT    0 = PointCloud2 (dashboard, default),
#                        1 = CustomMsg (direct FAST-LIO2 input),
#                        2 = PointCloud2 in the driver2 type
#                        Only the standalone recorder sets 1; the dashboard
#                        and scripts/start_all.sh always use 0.
set -e

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$HERE"

# ROS Melodic is Python 2. A Python 3 environment on PYTHONPATH makes
# roslaunch/rospy fail at import time, so the driver never publishes.
# shellcheck source=scripts/ros_py2_env.sh
source "$HERE/scripts/ros_py2_env.sh"
ros_py2_sanitize

ROS_SETUP="${ROS_SETUP:-/opt/ros/melodic/setup.bash}"
DRY_RUN=0
PROFILE_REQUESTED=""

usage() {
  sed -n '2,36p' "$0" | sed 's/^# \{0,1\}//' >&2
}

while [ $# -gt 0 ]; do
  case "$1" in
    --lidar-ip)
      [ $# -ge 2 ] || { echo "start_live: $1 needs a value" >&2; exit 2; }
      LIVOX_IP="$2"; shift 2 ;;
    --lidar-ip=*) LIVOX_IP="${1#*=}"; shift ;;
    --host-ip)
      [ $# -ge 2 ] || { echo "start_live: $1 needs a value" >&2; exit 2; }
      LIVOX_HOST_CIDR="$2"; shift 2 ;;
    --host-ip=*) LIVOX_HOST_CIDR="${1#*=}"; shift ;;
    --iface)
      [ $# -ge 2 ] || { echo "start_live: $1 needs a value" >&2; exit 2; }
      LIVOX_IFACE="$2"; shift 2 ;;
    --iface=*) LIVOX_IFACE="${1#*=}"; shift ;;
    --nano) PROFILE_REQUESTED="nano"; shift ;;
    --laptop) PROFILE_REQUESTED="laptop"; shift ;;
    --profile)
      [ $# -ge 2 ] || { echo "start_live: --profile needs a name" >&2; exit 2; }
      PROFILE_REQUESTED="$2"; shift 2 ;;
    --profile=*) PROFILE_REQUESTED="${1#*=}"; shift ;;
    --no-net) LIVOX_SETUP_NET=0; shift ;;
    --dry-run) DRY_RUN=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "start_live: unknown option: $1" >&2; usage; exit 2 ;;
  esac
done

# Machine profile: the Livox port and addresses for this machine.  Applied
# after the command line so --iface/--lidar-ip/--host-ip always win, and before
# the defaults below so the profile can supply them.
# shellcheck source=scripts/machine_profile.sh
source "$HERE/scripts/machine_profile.sh"
if ! machine_profile_apply "$HERE" "$PROFILE_REQUESTED"; then
  exit 2
fi

LIVOX_IP="${LIVOX_IP:-10.77.77.193}"
LIVOX_HOST_IP="${LIVOX_HOST_IP:-10.77.77.5}"
LIVOX_HOST_CIDR="${LIVOX_HOST_CIDR:-${LIVOX_HOST_IP}/24}"
LIVOX_IFACE="${LIVOX_IFACE:-}"
LIVOX_LAUNCH="${LIVOX_LAUNCH:-livox_mid360s_live.launch}"
LIVOX_CONFIG_TEMPLATE="${LIVOX_CONFIG_TEMPLATE:-$HERE/ros_pkg/lidar_web_bridge/config/livox_MID360s_live.json}"
LIVOX_SETUP_NET="${LIVOX_SETUP_NET:-1}"
LIVOX_START_DRIVER="${LIVOX_START_DRIVER:-1}"
LIVOX_NM_UNMANAGE="${LIVOX_NM_UNMANAGE:-1}"
LIVOX_READY_TIMEOUT="${LIVOX_READY_TIMEOUT:-25}"
LIVOX_READY_CHECK="${LIVOX_READY_CHECK:-1}"
# 0 = sensor_msgs/PointCloud2 on /livox/lidar (dashboard + converter path)
# 1 = livox_ros_driver2/CustomMsg on /livox/lidar (direct FAST-LIO2 input)
# 2 = livox_ros_driver2/PointCloud2
# The dashboard needs 0; scripts/start_record.sh may request 1 when its
# FAST-LIO2 build was compiled against livox_ros_driver2.
LIVOX_XFER_FORMAT="${LIVOX_XFER_FORMAT:-0}"
case "$LIVOX_XFER_FORMAT" in
  0|1|2) ;;
  *) echo "[live] ERROR: LIVOX_XFER_FORMAT must be 0, 1 or 2" >&2; exit 2 ;;
esac

# --host-ip may be given without a prefix.
case "$LIVOX_HOST_CIDR" in
  */*) ;;
  *) LIVOX_HOST_CIDR="${LIVOX_HOST_CIDR}/24" ;;
esac
LIVOX_HOST_IP="${LIVOX_HOST_CIDR%%/*}"

warn() { echo "[live] $*" >&2; }
die()  { echo "[live] ERROR: $*" >&2; exit 1; }

# Run a privileged command directly when already root, otherwise through sudo
# without prompting (so this still works when start_all.sh backgrounds us).
priv() {
  if [ "$(id -u)" = "0" ]; then
    "$@"
  elif sudo -n true 2>/dev/null; then
    sudo -n "$@"
  else
    return 127
  fi
}

# Use the interface that already has the host address, otherwise one on the
# LiDAR's subnet, otherwise the usual dedicated Ethernet port.
detect_iface() {
  local iface="" lidar_net
  if [ -n "$LIVOX_IFACE" ]; then
    echo "$LIVOX_IFACE"
    return
  fi
  iface=$(ip -o -4 addr show 2>/dev/null \
    | awk -v ip="$LIVOX_HOST_IP" '$4 ~ ("^" ip "/") {print $2; exit}')
  if [ -z "$iface" ]; then
    lidar_net="${LIVOX_IP%.*}."
    iface=$(ip -o -4 addr show 2>/dev/null \
      | awk -v net="$lidar_net" '$4 ~ ("^" net) {print $2; exit}')
  fi
  if [ -z "$iface" ] && ip link show enp0s31f6 >/dev/null 2>&1; then
    iface=enp0s31f6
  fi
  if [ -z "$iface" ]; then
    iface=$(ip -o link show 2>/dev/null \
      | awk -F': ' '$2 != "lo" {print $2; exit}')
  fi
  echo "$iface"
}

IFACE="$(detect_iface)"
[ -n "$IFACE" ] || die "no network interface found; pass --iface <name>"

RUNTIME_DIR="${LIVOX_RUNTIME_DIR:-${TMPDIR:-/tmp}/lidar_live}"
CONFIG_PATH="$RUNTIME_DIR/MID360s_config.json"

[ -f "$LIVOX_CONFIG_TEMPLATE" ] || die "config template not found: $LIVOX_CONFIG_TEMPLATE"

# Write the config that the driver will use. The driver binds its data sockets
# to host_ip, so this must match an address actually present on IFACE.
mkdir -p "$RUNTIME_DIR"
sed -e "s/__LIDAR_IP__/${LIVOX_IP}/g" \
    -e "s/__HOST_IP__/${LIVOX_HOST_IP}/g" \
    "$LIVOX_CONFIG_TEMPLATE" > "$CONFIG_PATH"

host_is_set() {
  ip -o -4 addr show dev "$IFACE" 2>/dev/null \
    | awk '{print $4}' | grep -qx "$LIVOX_HOST_IP/.*"
}

# Bring the link up and add the host address. `sudo -n` avoids an unexpected
# password prompt when start_all.sh runs this in the background; if it is not
# available the exact commands are printed and the script stops before starting
# a driver that could not receive any data.
if [ "$LIVOX_SETUP_NET" = "1" ] && [ "$DRY_RUN" = "0" ]; then
  if ! priv true 2>/dev/null; then
    warn "network setup needs root and sudo has no cached credentials."
    warn "run these once in another terminal, then re-run --live:"
    warn "  sudo ip link set $IFACE up"
    warn "  sudo ip addr add $LIVOX_HOST_CIDR dev $IFACE"
    die "network is not configured; run the two sudo commands above, then retry --live
       (or pass --no-net if the interface is already set up)"
  fi

  # NetworkManager manages this port with its default DHCP profile.  It can
  # deactivate the link or flush a manually added address while the driver is
  # starting, and the SDK's broadcast discovery then fails with ENETUNREACH
  # ("Detection lidars failed, Send to lidar failed") even though ping worked
  # a moment earlier.  A dedicated sensor port must not be reconfigured from
  # under us.  Restore with:
  #   sudo nmcli device set <iface> managed yes
  if [ "$LIVOX_NM_UNMANAGE" = "1" ] && command -v nmcli >/dev/null 2>&1; then
    if priv nmcli device set "$IFACE" managed no >/dev/null 2>&1; then
      echo "[live] NetworkManager no longer manages $IFACE"
      echo "[live] (undo later with: sudo nmcli device set $IFACE managed yes)"
    fi
  fi
  if host_is_set; then
    echo "[live] $IFACE already has $LIVOX_HOST_IP"
  fi

  priv ip link set "$IFACE" up || die "cannot bring up $IFACE"
  priv ip addr replace "$LIVOX_HOST_CIDR" dev "$IFACE" \
    || die "cannot add $LIVOX_HOST_CIDR to $IFACE"
  host_is_set || die "could not add $LIVOX_HOST_CIDR to $IFACE"
  echo "[live] $IFACE configured with $LIVOX_HOST_CIDR"

  # Verify the address actually survives the next moment, which is exactly
  # what fails when another manager is still fighting for the interface.
  sleep 1
  host_is_set \
    || die "$IFACE lost $LIVOX_HOST_IP right after configuration (NetworkManager still managing it?)"

  if ping -c 1 -W 1 -I "$IFACE" "$LIVOX_IP" >/dev/null 2>&1; then
    echo "[live] LiDAR reachable at $LIVOX_IP"
  else
    warn "no ping reply from $LIVOX_IP on $IFACE yet; check the cable/LiDAR power"
    warn "the driver will keep retrying"
  fi

  # Reproduce the SDK's discovery broadcast here so a broken route is reported
  # with the real errno instead of showing up as a driver log line seconds
  # later.  The SDK binds to host_ip and sends to 255.255.255.255:56000.
  if command -v python3 >/dev/null 2>&1; then
    if ! python3 - "$LIVOX_HOST_IP" <<'PY'
import errno
import socket
import sys

host = sys.argv[1]
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
try:
    sock.bind((host, 0))
    sock.sendto(b"livox-discovery-test", ("255.255.255.255", 56000))
except OSError as exc:
    sys.stderr.write(
        "discovery broadcast from %s failed: %s (%s)\n"
        % (host, errno.errorcode.get(exc.errno, exc.errno), exc)
    )
    sys.exit(1)
PY
    then
      die "cannot send the LiDAR discovery broadcast; the driver would never see the sensor"
    fi
    echo "[live] discovery broadcast from $LIVOX_HOST_IP works"
  fi
fi

if [ "$DRY_RUN" = "1" ]; then
  cat <<EOF
DRY RUN -- no network or ROS command was executed.

  interface      : $IFACE
  host address   : $LIVOX_HOST_CIDR
  LiDAR address  : $LIVOX_IP
  driver config  : $CONFIG_PATH (generated from $LIVOX_CONFIG_TEMPLATE)
  ROS setup      : $ROS_SETUP
  Livox workspace: ${LIVOX_WS_SETUP:-auto ($HOME/ws_livox, $HOME/livox_ws, ...)}
  launch file    : $LIVOX_LAUNCH
  topics         : /livox/lidar (xfer_format=$LIVOX_XFER_FORMAT), /livox/imu (Imu)
  setup network  : $LIVOX_SETUP_NET
  start driver   : $LIVOX_START_DRIVER
EOF
  exit 0
fi

[ -f "$ROS_SETUP" ] || die "ROS setup not found: $ROS_SETUP"
# shellcheck disable=SC1090
source "$ROS_SETUP"

# Find a workspace that actually built livox_ros_driver2.
LIVOX_WS_SETUP="${LIVOX_WS_SETUP:-}"
if [ -z "$LIVOX_WS_SETUP" ]; then
  for _ws in "$HOME/ws_livox" "$HOME/livox_ws" "$HOME/catkin_ws" "$HOME/ws_livox_backup"; do
    if [ -f "$_ws/devel/setup.bash" ]; then
      LIVOX_WS_SETUP="$_ws/devel/setup.bash"
      break
    fi
  done
  unset _ws
fi
[ -n "$LIVOX_WS_SETUP" ] || die "no Livox workspace found; set LIVOX_WS_SETUP=<ws>/devel/setup.bash"
[ -f "$LIVOX_WS_SETUP" ] || die "Livox workspace setup not found: $LIVOX_WS_SETUP"

source "$LIVOX_WS_SETUP"
# start_bridge.sh/start_slam.sh add this package themselves, but this script
# needs it to find lidar_web_bridge/launch/livox_mid360s_live.launch.
export ROS_PACKAGE_PATH="${HERE}/ros_pkg:${ROS_PACKAGE_PATH:-}"

if ! rospack find livox_ros_driver2 >/dev/null 2>&1; then
  die "livox_ros_driver2 not found after sourcing $LIVOX_WS_SETUP
       build it with: cd ${LIVOX_WS_SETUP%/devel/setup.bash} && catkin_make"
fi

if [ "$LIVOX_START_DRIVER" = "0" ]; then
  echo "[live] LIVOX_START_DRIVER=0; not starting the driver"
  echo "[live] expecting /livox/lidar and /livox/imu from an already-running driver"
  exit 0
fi

# Reuse a driver that is already up instead of registering a second node with
# the same name (ROS would shut the first one down).
#
# This used to park the script in `while :; do sleep 3600; done` so that a
# parent `start_all.sh` kept a live child.  The side effect was a process that
# never returned and looked like a hang: running `start_live.sh` (or
# `start_all.sh --live`) a second time printed one line and then spun forever.
# Exit cleanly instead; start_all.sh treats rc 0 as "driver already up".
if rosnode list 2>/dev/null | grep -qx "/livox_lidar_publisher2"; then
  echo "[live] Livox driver already running; reusing /livox/lidar and /livox/imu"
  echo "[live] nothing to start (rc 0)"
  exit 0
fi

echo "[live] interface $IFACE, host $LIVOX_HOST_IP, LiDAR $LIVOX_IP"
echo "[live] config $CONFIG_PATH"
echo "[live] launching $LIVOX_LAUNCH (xfer_format=$LIVOX_XFER_FORMAT; IMU on /livox/imu)"
if [ "$LIVOX_XFER_FORMAT" = "0" ]; then
  echo "[live]   /livox/lidar = sensor_msgs/PointCloud2"
else
  echo "[live]   /livox/lidar = livox_ros_driver2/$( [ "$LIVOX_XFER_FORMAT" = "1" ] && echo CustomMsg || echo PointCloud2 )"
fi

# Report whether frames actually arrive.  A registered-but-silent topic looks
# like a working driver in the log, but leaves the dashboard empty, so say so
# explicitly and print the checks that usually explain it.
if [ "$LIVOX_READY_CHECK" = "1" ]; then
  (
    sleep "$LIVOX_READY_TIMEOUT"
    if ! rostopic list 2>/dev/null | grep -qx "/livox/lidar"; then
      echo "[live] ERROR: /livox/lidar never appeared after ${LIVOX_READY_TIMEOUT}s" >&2
    elif timeout 8 rostopic echo -n1 /livox/lidar >/dev/null 2>&1; then
      echo "[live] /livox/lidar is publishing frames"
      exit 0
    else
      echo "[live] ERROR: /livox/lidar exists but no frame arrived in 8s" >&2
    fi
    {
      echo "[live] --- live diagnostics ---"
      echo "[live] interface:"
      ip -br addr show "$IFACE" 2>&1 | sed 's/^/[live]   /'
      echo "[live] route to $LIVOX_IP:"
      ip route get "$LIVOX_IP" 2>&1 | sed 's/^/[live]   /'
      echo "[live] ARP neighbour:"
      ip neigh show dev "$IFACE" 2>&1 | sed 's/^/[live]   /'
      echo "[live] ping on $IFACE:"
      ping -c 2 -W 1 -I "$IFACE" "$LIVOX_IP" 2>&1 | sed 's/^/[live]   /'
      echo "[live] check: LiDAR power/cable, no other Livox Viewer/SDK/driver using the sensor,"
      echo "[live]        and that $IFACE still has $LIVOX_HOST_IP (NetworkManager can remove it)."
    } >&2
  ) &
fi

exec roslaunch lidar_web_bridge "$LIVOX_LAUNCH" \
  user_config_path:="$CONFIG_PATH" \
  xfer_format:="$LIVOX_XFER_FORMAT" \
  multi_topic:=0 \
  publish_freq:=10.0 \
  frame_id:=livox_frame

