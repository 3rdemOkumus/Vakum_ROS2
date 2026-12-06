#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
exec pixi run python "$WS/01_node/ilk_node.py" "$@"
