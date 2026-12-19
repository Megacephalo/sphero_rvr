#!/usr/bin/env bash
# Compare the ROS packages installed on two hosts (e.g. laptop and robot).
#
#   check_ros_versions.sh <host-a.txt> <host-b.txt>
#
# Each file is the output of
#   dpkg-query -W -f='${Package} ${Version}\n' 'ros-humble-*'
# (setup_zenoh.sh --dump-versions prints it). The Debian build suffix ("-1jammy.<date>") is
# ignored, because the same upstream release is built on different dates per architecture.
# Prints "<package> <version-a> <version-b>" for each shared package whose upstream version
# differs and exits 1 if there is any. Packages installed on only one host are listed but do
# not fail the check.
set -euo pipefail

if [[ $# -ne 2 || ! -r "$1" || ! -r "$2" ]]; then
  echo "usage: $0 <host-a-versions.txt> <host-b-versions.txt>" >&2
  exit 2
fi

upstream() {
  sed -E 's/-[0-9]+jammy[^ ]*$//' "$1" | awk 'NF == 2' | sort -k1,1
}

a=$(upstream "$1")
b=$(upstream "$2")

mismatches=$(join <(echo "$a") <(echo "$b") | awk '$2 != $3')
only_a=$(join -v1 <(echo "$a") <(echo "$b") | cut -d' ' -f1)
only_b=$(join -v2 <(echo "$a") <(echo "$b") | cut -d' ' -f1)

if [[ -n "$only_a" ]]; then
  echo "Only on $(basename "$1"):"
  echo "$only_a" | sed 's/^/  /'
fi
if [[ -n "$only_b" ]]; then
  echo "Only on $(basename "$2"):"
  echo "$only_b" | sed 's/^/  /'
fi

if [[ -n "$mismatches" ]]; then
  echo "Version mismatches ($(echo "$mismatches" | wc -l)):"
  echo "$mismatches"
  exit 1
fi
echo "All shared packages match."
