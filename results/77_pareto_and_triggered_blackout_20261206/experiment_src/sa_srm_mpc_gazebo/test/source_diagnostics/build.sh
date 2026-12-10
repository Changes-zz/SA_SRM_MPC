#!/usr/bin/env bash
# Build temporary diagnostic tools; no production plugin is altered.
set -euo pipefail
source_dir="$(cd "$(dirname "$0")" && pwd)"
out_dir=/tmp/r1_source_diagnostics
mkdir -p "$out_dir/bin"
c++ -O2 -shared -fPIC "$source_dir/world_probe.cpp" -o "$out_dir/libworld_probe.so" $(pkg-config --cflags --libs gazebo)
c++ -O2 -shared -fPIC "$source_dir/rcl_publish_trace.cpp" -o "$out_dir/librcl_trace.so" -ldl -pthread
c++ -O2 "$source_dir/native_stats.cpp" -o "$out_dir/native_stats" $(pkg-config --cflags --libs gazebo)
cat > "$out_dir/bin/gzserver" <<'WRAPPER'
#!/bin/sh
export LD_PRELOAD=/tmp/r1_source_diagnostics/librcl_trace.so
exec /usr/bin/gzserver "$@"
WRAPPER
chmod +x "$out_dir/bin/gzserver"
