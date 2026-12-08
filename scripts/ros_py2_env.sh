#!/usr/bin/env bash
# Keep ROS Melodic's Python 2 processes away from Python 3 packages.
#
# When a Python 3 environment is active, PYTHONPATH can contain Python 3
# site-packages (a venv, ~/.local/lib/python3.6/site-packages, conda, ...).
# ROS Melodic's tools (roscore, rosnode, roslaunch, rosbag, every rospy node)
# are Python 2, and importing those packages fails with a SyntaxError such as
#
#   File ".../rospkg/rospack.py", line 76
#     raise InvalidManifest(...) from e
#   SyntaxError: invalid syntax
#
# The symptom is a working dashboard whose SLAM backend stays OFFLINE because
# the exporter never starts. This helper drops only entries that belong to a
# Python 3 installation; genuine Python 2 paths are kept.
#
# Usage (source, then call before running any ROS command):
#   source "$HERE/scripts/ros_py2_env.sh"
#   ros_py2_sanitize

# Print PYTHONPATH with Python 3 entries removed.
ros_py2_clean_pythonpath() {
  local entry out=""
  local IFS=:
  for entry in ${PYTHONPATH:-}; do
    [ -n "$entry" ] || continue
    case "$entry" in
      *python3*) continue ;;
    esac
    out="${out:+$out:}$entry"
  done
  printf '%s' "$out"
}

# Export the sanitized PYTHONPATH for this shell and every child process.
ros_py2_sanitize() {
  PYTHONPATH="$(ros_py2_clean_pythonpath)"
  export PYTHONPATH
}
