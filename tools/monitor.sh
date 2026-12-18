#!/usr/bin/env bash
# Starts or stops the live dashboard on the Pi:
#   - foxglove_bridge plus the DOFBOT model, inside the dofbot container (port 8765)
#   - the arm driver and its Arm Console (port 8081), which needs Yahboom's YahboomArm.pyc stopped
#   - Lichtblick, a web dashboard in its own container (port 8080), preloaded with
#     tools/dashboard/fyp_dashboard.json
# Open http://<pi>.local:8080/?ds=foxglove-websocket&ds.url=ws://<pi>.local:8765 in Chrome.
# Log goes to /tmp/monitor.log in the dofbot container.
# Usage (on the Pi): tools/monitor.sh start|stop|status|yahboom
#   yahboom  stops the dashboard and hands the arm back to Yahboom's app
set -euo pipefail

REPO="$(cd "$(dirname "$0")/.." && pwd)"
CONTAINER=dofbot
UI_CONTAINER=lichtblick
UI_IMAGE=ghcr.io/lichtblick-suite/lichtblick:1.32.1
LAYOUT="$REPO/tools/dashboard/fyp_dashboard.json"
HOST="$(hostname).local"
# While this file exists the container's .bashrc does not start Yahboom's app (see container_setup.sh).
OWNER_FLAG="$HOME/colcon_ws/.fyp_arm_owns_arm"
YAHBOOM_APP="python3 /root/APP_DOFBOT/[Y]ahboomArm.pyc"
URL="http://$HOST:8080/?ds=foxglove-websocket&ds.url=ws://$HOST:8765"
# colcon_ws provides fyp_monitor and fyp_arm.
ROS_ENV="source /opt/ros/humble/setup.bash && source /root/dofbot_ws/install/setup.bash \
&& source /root/colcon_ws/install/setup.bash && export ROS_DOMAIN_ID=62"

stop_yahboom_app() {
  docker exec "$CONTAINER" pkill -INT -f "$YAHBOOM_APP" || return 0
  sleep 2
  docker exec "$CONTAINER" pkill -KILL -f "$YAHBOOM_APP" || true
  echo "Stopped Yahboom's app, the arm driver now owns the arm"
}

running() { docker exec "$CONTAINER" pgrep -f "lib/foxglove_bridge/foxglove_bridge" >/dev/null 2>&1; }
ui_running() { [ "$(docker inspect -f '{{.State.Running}}' "$UI_CONTAINER" 2>/dev/null)" = true ]; }

case "${1:-}" in
  start)
    # At boot the dofbot container is started by Yahboom's login script, so wait for it.
    for _ in $(seq 300); do
      [ "$(docker inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null)" = true ] && break
      sleep 1
    done
    touch "$OWNER_FLAG"
    stop_yahboom_app
    if running; then
      echo "Bridge already running"
    else
      docker exec -d "$CONTAINER" bash -c "$ROS_ENV && ros2 launch fyp_monitor monitor.launch.py > /tmp/monitor.log 2>&1"
      echo "Bridge started on port 8765"
    fi
    # Lichtblick copies the layout into its page when the container starts, so recreate it
    # each time to pick up layout changes.
    docker rm -f "$UI_CONTAINER" >/dev/null 2>&1 || true
    docker run -d --name "$UI_CONTAINER" --restart unless-stopped -p 8080:8080 \
      -v "$LAYOUT:/lichtblick/default-layout.json" "$UI_IMAGE" >/dev/null
    echo "Dashboard: $URL"
    echo "Arm Console: http://$HOST:8081"
    ;;
  stop)
    docker exec "$CONTAINER" pkill -INT -f "ros2 launch fyp_monitor" && echo "Bridge stopping" \
      || echo "Bridge was not running"
    docker rm -f "$UI_CONTAINER" >/dev/null 2>&1 && echo "Lichtblick stopped" || true
    for _ in $(seq 20); do
      running || break
      sleep 0.5
    done
    ;;
  yahboom)
    "$0" stop
    rm -f "$OWNER_FLAG"
    docker exec -d "$CONTAINER" bash -c "python3 /root/APP_DOFBOT/YahboomArm.pyc > /tmp/yahboom_app.log 2>&1"
    echo "Yahboom's app started, run tools/monitor.sh start to take the arm back"
    ;;
  status)
    running && echo "Bridge and arm driver: running (ports 8765, 8081)" || echo "Bridge and arm driver: stopped"
    ui_running && echo "Lichtblick: running on port 8080" || echo "Lichtblick: stopped"
    echo "Dashboard: $URL"
    echo "Arm Console: http://$HOST:8081"
    docker exec "$CONTAINER" tail -3 /tmp/monitor.log 2>/dev/null || true
    ;;
  *)
    echo "Usage: $0 start|stop|status|yahboom" >&2
    exit 1
    ;;
esac
