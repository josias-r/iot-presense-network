#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

TRACKER_ID="${TRACKER_ID:-pi_main}"
TRACKER_HOST="${TRACKER_HOST:-0.0.0.0}"
TRACKER_PORT="${TRACKER_PORT:-8080}"
MIN_HITS="${MIN_HITS:-3}"

PIR_WEST_PIN="${PIR_WEST_PIN:-2}"
PIR_MID_PIN="${PIR_MID_PIN:-3}"
PIR_EAST_PIN="${PIR_EAST_PIN:-4}"
BUTTON_PIN="${BUTTON_PIN:-7}"

SIGN_WEST_PIN="${SIGN_WEST_PIN:-5}"
SIGN_EAST_PIN="${SIGN_EAST_PIN:-6}"
SIGN_RADIUS="${SIGN_RADIUS:-45}"
SIGN_BLINK="${SIGN_BLINK:-0.3}"

if [[ -n "${VIRTUAL_ENV:-}" ]]; then
  if [[ ! -x "${VIRTUAL_ENV}/bin/mesh-tracker" || ! -x "${VIRTUAL_ENV}/bin/mesh-pir-sensor" || ! -x "${VIRTUAL_ENV}/bin/mesh-led-sign" ]]; then
    echo "Installing mesh-activity editable into active venv: ${VIRTUAL_ENV}"
    if command -v uv >/dev/null 2>&1; then
      uv pip install --python "${VIRTUAL_ENV}/bin/python" -e "$REPO_ROOT"
    else
      "${VIRTUAL_ENV}/bin/pip" install -e "$REPO_ROOT"
    fi
  fi
  run_node() {
    local cmd="$1"
    shift
    "${VIRTUAL_ENV}/bin/${cmd}" "$@"
  }
else
  run_node() {
    uv run --project "$REPO_ROOT" "$@"
  }
fi

PIDS=()
CLEANED_UP=0

cleanup() {
  if [[ "$CLEANED_UP" -eq 1 ]]; then
    return
  fi
  CLEANED_UP=1

  if [[ ${#PIDS[@]} -gt 0 ]]; then
    echo ""
    echo "Stopping ${#PIDS[@]} mesh node process(es)..."
    for pid in "${PIDS[@]}"; do
      if kill -0 "$pid" 2>/dev/null; then
        kill -INT "$pid" 2>/dev/null || true
      fi
    done

    for _ in {1..20}; do
      local alive=0
      for pid in "${PIDS[@]}"; do
        if kill -0 "$pid" 2>/dev/null; then
          alive=1
          break
        fi
      done
      if [[ "$alive" -eq 0 ]]; then
        break
      fi
      sleep 0.1
    done

    for pid in "${PIDS[@]}"; do
      if kill -0 "$pid" 2>/dev/null; then
        kill -TERM "$pid" 2>/dev/null || true
      fi
    done
    wait "${PIDS[@]}" 2>/dev/null || true
  fi
}

trap cleanup INT TERM EXIT

BLINK_ARGS=()
if [[ -n "$SIGN_BLINK" ]]; then
  BLINK_ARGS=(--blink "$SIGN_BLINK")
fi

echo "Starting IoT Wildlife Mesh Raspberry Pi nodes (7 separate processes)..."
echo "  Tracker : id=${TRACKER_ID}, map=http://${TRACKER_HOST}:${TRACKER_PORT}/, min_hits=${MIN_HITS}"
echo "  Signs   : sign_west=D${SIGN_WEST_PIN}, sign_east=D${SIGN_EAST_PIN} (radius=${SIGN_RADIUS}m, blink=${SIGN_BLINK:-steady})"
echo "  Sensors : pir_west=D${PIR_WEST_PIN} (pir), pir_mid=D${PIR_MID_PIN} (pir), pir_east=D${PIR_EAST_PIN} (digital-pir), btn_east=D${BUTTON_PIN} (button)"
echo "Press Ctrl+C to stop all nodes cleanly."
echo ""

run_node mesh-tracker --id "$TRACKER_ID" --host "$TRACKER_HOST" --port "$TRACKER_PORT" --min-hits "$MIN_HITS" &
PIDS+=("$!")

sleep 0.5

run_node mesh-led-sign --id sign_west --pin "$SIGN_WEST_PIN" --lat 47.378000 --lon 8.542337 --radius "$SIGN_RADIUS" "${BLINK_ARGS[@]}" &
PIDS+=("$!")

run_node mesh-led-sign --id sign_east --pin "$SIGN_EAST_PIN" --lat 47.378000 --lon 8.544459 --radius "$SIGN_RADIUS" "${BLINK_ARGS[@]}" &
PIDS+=("$!")

run_node mesh-pir-sensor --id pir_west --pin "$PIR_WEST_PIN" --model pir --lat 47.378000 --lon 8.543000 &
PIDS+=("$!")

run_node mesh-pir-sensor --id pir_mid --pin "$PIR_MID_PIN" --model pir --lat 47.378000 --lon 8.543265 &
PIDS+=("$!")

run_node mesh-pir-sensor --id pir_east --pin "$PIR_EAST_PIN" --model digital-pir --lat 47.378000 --lon 8.543531 &
PIDS+=("$!")

run_node mesh-pir-sensor --id btn_east --pin "$BUTTON_PIN" --model button --lat 47.378000 --lon 8.543796 &
PIDS+=("$!")

wait "${PIDS[@]}"
