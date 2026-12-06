#!/usr/bin/env bash
set -e
WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
git -C "$WS" pull --ff-only
echo "Guncelleme tamamlandi. C++ degisti ise rbuild calistir."
