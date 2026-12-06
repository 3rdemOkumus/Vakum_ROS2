#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
echo "VAKUM SENSORU - PYTHON (SANAL)"
exec pixi run python "$WS/02_publisher/pressure_publisher.py" "$@"
