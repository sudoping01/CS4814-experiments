#!/bin/bash
HERE="$(cd "$(dirname "$0")" && pwd)"
[ -f "$HERE/server.pid" ] && kill "$(cat "$HERE/server.pid")" 2>/dev/null && rm -f "$HERE/server.pid" && echo stopped
