#!/bin/sh
set -eu
base=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
install -D -m 644 "$base/src/pose_setup/bridge.py" /home/alisa/dream_chaser_match_support/tools/pose_setup/bridge.py
