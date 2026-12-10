#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

BTN1_PIN="${BTN1_PIN:-2}"
BTN2_PIN="${BTN2_PIN:-3}"
BTN3_PIN="${BTN3_PIN:-4}"

if [[ -n "${VIRTUAL_ENV:-}" ]]; then
  if [[ ! -x "${VIRTUAL_ENV}/bin/mesh-pir-sensor" ]]; then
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
    echo "Stopping ${#PIDS[@]} button sensor process(es)..."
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

echo "Starting diagonal button sensor nodes toward sign_east (3 separate processes)..."
echo "  Buttons : btn_diag_1=D${BTN1_PIN}, btn_diag_2=D${BTN2_PIN}, btn_diag_3=D${BTN3_PIN} (30deg diagonal -> sign_east)"
echo "Press Ctrl+C to stop all button nodes cleanly."
echo ""

run_node mesh-pir-sensor --id btn_diag_1 --pin "$BTN1_PIN" --model button --lat 47.378404 --lon 8.543425 &
PIDS+=("$!")

run_node mesh-pir-sensor --id btn_diag_2 --pin "$BTN2_PIN" --model button --lat 47.378314 --lon 8.543655 &
PIDS+=("$!")

run_node mesh-pir-sensor --id btn_diag_3 --pin "$BTN3_PIN" --model button --lat 47.378225 --lon 8.543885 &
PIDS+=("$!")

wait "${PIDS[@]}"
