#!/usr/bin/env bash
# Query the docking status from inside the robot core container.
#
# Output:
#   DOCK_PROBE_JSON={...}   (single JSON line on stdout)
#
# The script only reads ROS topics and does not modify robot state.

set -u -o pipefail

CONTAINER="capella-ros-core-1"
SAMPLE_SECONDS="5"

usage() {
  cat <<'USAGE'
Usage: check_dock_status.sh [--container NAME] [--sample-seconds N]

  --container NAME       Core container name (default: capella-ros-core-1)
  --sample-seconds N     Observation window in seconds (default: 5)

Prints one DOCK_PROBE_JSON=... line on stdout.
Exit code 0 if ok=true, 1 otherwise.
USAGE
}

emit_json_error() {
  local stage="$1"
  local message="$2"
  printf 'DOCK_PROBE_JSON={"ok":false,"stage":"%s","message":"%s","state_seen":false}\n' \
    "$stage" "$message"
}

while [ "$#" -gt 0 ]; do
  case "$1" in
    --container)
      if [ "$#" -lt 2 ]; then
        emit_json_error "argument" "missing value for --container"
        exit 1
      fi
      CONTAINER="$2"
      shift 2
      ;;
    --sample-seconds)
      if [ "$#" -lt 2 ]; then
        emit_json_error "argument" "missing value for --sample-seconds"
        exit 1
      fi
      SAMPLE_SECONDS="$2"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      emit_json_error "argument" "unknown argument"
      exit 1
      ;;
  esac
done

if [ -z "$CONTAINER" ] || [[ ! "$CONTAINER" =~ ^[A-Za-z0-9_.-]+$ ]]; then
  emit_json_error "argument" "invalid container name"
  exit 1
fi
if [[ ! "$SAMPLE_SECONDS" =~ ^[0-9]+$ ]] || [ "$SAMPLE_SECONDS" -lt 1 ]; then
  emit_json_error "argument" "sample-seconds must be a positive integer"
  exit 1
fi

if ! command -v docker >/dev/null 2>&1; then
  emit_json_error "docker" "docker command not found"
  exit 1
fi

running="$(docker inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null || true)"
if [ "$running" != "true" ]; then
  emit_json_error "docker" "container ${CONTAINER} is not running or is not accessible"
  exit 1
fi

# Source the workspace environment inside the container (in preference order),
# then feed the Python probe through stdin so no extra file is needed in the container.
INNER_COMMAND='for f in /capella/setup.bash /opt/ros/humble/setup.bash /opt/ros2_humble/install/setup.bash; do if [ -f "$f" ]; then . "$f" >/dev/null 2>&1; break; fi; done; exec python3 -u -'

OUTER_TIMEOUT=$((SAMPLE_SECONDS + 15))

run_probe() {
  if command -v timeout >/dev/null 2>&1; then
    timeout "${OUTER_TIMEOUT}s" docker exec \
      -e "DOCK_SAMPLE_SECONDS=${SAMPLE_SECONDS}" \
      -e "PYTHONUNBUFFERED=1" \
      -i "$CONTAINER" bash -c "$INNER_COMMAND"
  else
    docker exec \
      -e "DOCK_SAMPLE_SECONDS=${SAMPLE_SECONDS}" \
      -e "PYTHONUNBUFFERED=1" \
      -i "$CONTAINER" bash -c "$INNER_COMMAND"
  fi
}

output="$(run_probe <<'PY'
import json
import os
import time

MARKER = "DOCK_PROBE_JSON="
result = {
    "ok": False,
    "stage": "ros",
    "message": "",
    "state_seen": False,
    "has_contact": None,
    "is_docking": None,
    "is_charging": None,
    "sample_seconds": 5.0,
    "error_code": None,
    "error_message": None,
    "error_source": None,
    "error_session_id": None,
}


def emit():
    print(MARKER + json.dumps(result, ensure_ascii=True, separators=(",", ":")))
    raise SystemExit(0 if result["ok"] else 1)


try:
    sample_seconds = float(os.environ.get("DOCK_SAMPLE_SECONDS", "5"))
except Exception:
    sample_seconds = 5.0
result["sample_seconds"] = sample_seconds

try:
    import rclpy
    from rclpy.qos import (
        DurabilityPolicy,
        HistoryPolicy,
        QoSProfile,
        ReliabilityPolicy,
    )
    from capella_ros_service_interfaces.msg import ChargeState
    try:
        from capella_ros_dock_msgs.msg import ChargeErrorInfo
    except Exception:
        ChargeErrorInfo = None
except Exception as exc:
    result["stage"] = "ros"
    result["message"] = "ROS import failed: " + str(exc)
    emit()

state = {"msg": None}
error = {"msg": None}


def on_state(msg):
    state["msg"] = msg


def on_error(msg):
    error["msg"] = msg


node = None
initialized = False
probe_exception = None

try:
    rclpy.init(args=None)
    initialized = True
    node = rclpy.create_node("capella_dock_status_probe_" + str(os.getpid()))
    qos = QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
    )
    node.create_subscription(ChargeState, "/charger/state", on_state, qos)
    if ChargeErrorInfo is not None:
        node.create_subscription(
            ChargeErrorInfo, "/charge/error_info", on_error, qos
        )

    deadline = time.monotonic() + max(sample_seconds, 0.5)
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if error["msg"] is not None:
            break
except Exception as exc:
    probe_exception = "ROS probe failed: " + str(exc)
finally:
    try:
        if node is not None:
            node.destroy_node()
    except Exception:
        pass
    try:
        if initialized and rclpy.ok():
            rclpy.shutdown()
    except Exception:
        pass

if state["msg"] is not None:
    msg = state["msg"]
    result["state_seen"] = True
    result["has_contact"] = bool(msg.has_contact)
    result["is_docking"] = bool(msg.is_docking)
    result["is_charging"] = bool(msg.is_charging)

if error["msg"] is not None:
    msg = error["msg"]
    try:
        result["error_code"] = int(msg.code)
    except Exception:
        result["error_code"] = None
    result["error_message"] = str(getattr(msg, "message", ""))
    result["error_source"] = str(getattr(msg, "source", ""))
    result["error_session_id"] = str(getattr(msg, "session_id", ""))

if result["state_seen"] or error["msg"] is not None:
    result["ok"] = True
    result["stage"] = "ok"
    result["message"] = ""
else:
    result["ok"] = False
    result["stage"] = "ros"
    if probe_exception:
        result["message"] = probe_exception
    elif not result["message"]:
        result["message"] = (
            "no /charger/state message within %.1f seconds" % sample_seconds
        )

emit()
PY
  )"
probe_rc=$?

marker="$(printf '%s\n' "$output" | grep -a '^DOCK_PROBE_JSON=' | tail -n 1 || true)"
if [ -n "$marker" ]; then
  printf '%s\n' "$marker"
  # Forward any diagnostics (ROS setup output, rclpy logs, etc.) to stderr.
  printf '%s\n' "$output" | grep -av '^DOCK_PROBE_JSON=' >&2 || true
  case "$marker" in
    'DOCK_PROBE_JSON={"ok":true,'*)
      exit 0
      ;;
    *)
      exit 1
      ;;
  esac
fi

# No structured result: keep docker/ROS diagnostics on stderr and emit a JSON error.
printf '%s\n' "$output" >&2
if [ "$probe_rc" -eq 124 ]; then
  emit_json_error "probe" "docker exec timed out after ${OUTER_TIMEOUT}s"
else
  emit_json_error "probe" "probe failed (exit code ${probe_rc})"
fi
exit 1
