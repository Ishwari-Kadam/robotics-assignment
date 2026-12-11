#!/bin/bash
# One-command entrypoint: broker + web UI + 3 ROS 2 nodes. Ctrl+C / SIGTERM / end of demo => clean shutdown.
source /opt/ros/lyrical/setup.bash
cd /app/src
pids=()
cleanup() {
  trap - INT TERM EXIT
  kill "${pids[@]}" 2>/dev/null
  for _ in $(seq 30); do kill -0 "${pids[@]}" 2>/dev/null || break; sleep 0.1; done
  kill -9 "${pids[@]}" 2>/dev/null   # anything that ignored SIGTERM
  wait 2>/dev/null
}
trap 'cleanup; exit 130' INT TERM
trap cleanup EXIT

mosquitto -c /app/mosquitto.conf & pids+=($!)
python3 -m http.server 8080 -d /app/web >/dev/null 2>&1 & pids+=($!)
for _ in $(seq 100); do (echo > /dev/tcp/127.0.0.1/1883) 2>/dev/null && break; sleep 0.1; done

python3 gripper_iodd_node.py & pids+=($!)
python3 vision_publisher_node.py & pids+=($!)
sleep 2                                   # let the TF + first detections arrive
python3 pick_place_node.py & pnp=$!; pids+=($pnp)

wait "$pnp"; rc=$?                        # the demo ends when the orchestrator finishes
echo ">>> demo finished (exit code $rc)"
if [ "${HOLD:-0}" = "1" ]; then           # HOLD=1: keep UI/broker alive until Ctrl+C
  echo ">>> HOLD=1: open http://localhost:8080 - Ctrl+C to quit"
  sleep infinity & wait $!
fi
exit $rc
