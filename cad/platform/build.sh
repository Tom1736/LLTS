#!/usr/bin/env bash
# Render every printable platform part to STL, render previews, and pack 3MF plates.
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p stl
for p in platform test_clips test_footprints; do
    echo "rendering $p"
    openscad -D "part=\"$p\"" -o "stl/$p.stl" llts_platform.scad 2>&1 | grep -E "ECHO|WARNING|ERROR" | sed 's/^/  /' || true
done
python3 make_3mf.py
