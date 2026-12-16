#!/usr/bin/env bash
# Ortak yollar: script hangi dizinden çağrılırsa çağrılsın çalışır.
WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
PIXI_DIR="${ROS2_PIXI_DIR:-$HOME/ROS2_Robot}"
if [[ "${1:-}" == --resolve-only ]]; then
    return
fi
if [[ ! -f "$PIXI_DIR/pixi.toml" ]]; then
    echo "Pixi projesi bulunamadi: $PIXI_DIR" >&2
    exit 1
fi
cd "$PIXI_DIR"
