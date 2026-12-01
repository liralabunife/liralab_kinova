#!/bin/bash
# Aurovas web panel on the Jetson host (not in a container: it starts and stops the "aurovas" container).
#   panel/aurovas-panel.sh            start in the background, http://<jetson>:8095
#   panel/aurovas-panel.sh stop | log | status
DIR=$(cd "$(dirname "$0")" && pwd)
LOG=$HOME/.aurovas-panel.log
PORT=${PORT:-8095}
running() { pgrep -f "python3 $DIR/panel.py" >/dev/null; }
case "${1:-start}" in
  start)
    running && { echo "panel already running"; exit 0; }
    nohup python3 "$DIR/panel.py" --real --host 0.0.0.0 --port "$PORT" > "$LOG" 2>&1 &
    sleep 2; tail -3 "$LOG"
    for ip in $(hostname -I); do case $ip in 10.10.*|100.*) echo "open http://$ip:$PORT";; esac; done ;;
  stop)
    running || { echo "panel not running"; exit 0; }
    pkill -TERM -f "python3 $DIR/panel.py"
    for i in $(seq 30); do running || break; sleep 0.2; done
    running && { pkill -KILL -f "python3 $DIR/panel.py"; echo "panel killed"; } \
            || echo "panel stopped (the container and the C++ keep running)" ;;
  log)    tail -${2:-40} "$LOG" ;;
  status) running && echo "panel running" || echo "panel not running" ;;
  *) echo "usage: $0 [start|stop|log|status]"; exit 1 ;;
esac
