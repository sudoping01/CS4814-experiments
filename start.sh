#!/bin/bash
# Start the live page in the background: http://127.0.0.1:8300/ (log in server.log, pid in server.pid)
HERE="$(cd "$(dirname "$0")" && pwd)"
if [ -f "$HERE/server.pid" ] && kill -0 "$(cat "$HERE/server.pid")" 2>/dev/null; then echo "already running: $(cat "$HERE/server.pid")"; exit 0; fi
nohup "$HERE/py.sh" -m fp.server "$@" > "$HERE/server.log" 2>&1 < /dev/null &
echo $! > "$HERE/server.pid"; echo "started $(cat "$HERE/server.pid"): http://127.0.0.1:8300/"
