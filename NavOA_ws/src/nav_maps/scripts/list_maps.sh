#!/bin/bash
# List the maps stored in the nav_maps store.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"

if command -v rospack >/dev/null 2>&1 && rospack find nav_maps >/dev/null 2>&1; then
  MAP_DIR="$(rospack find nav_maps)/maps"
else
  MAP_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)/maps"
fi

echo "Maps in ${MAP_DIR}:"
if compgen -G "${MAP_DIR}"/*.pbstream >/dev/null 2>&1; then
  for pb in "${MAP_DIR}"/*.pbstream; do
    base="$(basename "$pb" .pbstream)"
    yaml=$([ -f "${MAP_DIR}/${base}.yaml" ] && echo "yaml" || echo "    ")
    pgm=$([ -f "${MAP_DIR}/${base}.pgm" ] && echo "pgm" || echo "   ")
    printf '  %-28s %s %s\n' "$base" "$yaml" "$pgm"
  done
else
  echo "  (no maps)"
fi
