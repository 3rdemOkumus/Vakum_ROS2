#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
exec pixi run ros2 topic echo /pressure_difference
