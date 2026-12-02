#!/usr/bin/env bash
set -euo pipefail

# Toros Team Y-04: Iki Ucakli Mini Talon V-Tail ArduPlane SITL + Gazebo Harmonic Test Baslatici
# Kullanim:
#   ./scripts/run_gazebo_sitl_test.sh             # Headless Gazebo Harmonic (V-Tail) + 2x ArduPlane + C++ GPS Lock
#   ./scripts/run_gazebo_sitl_test.sh --gui       # Gazebo 3D arayuzu ile ac (Mini Talon V-Tail)
#   ./scripts/run_gazebo_sitl_test.sh --sitl-only # Gazebo olmadan dahili ArduPlane fizigi ile hizli test

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ARDUPLANE_BIN="${ARDUPLANE_BIN:-/home/osman/ardupilot/build/sitl/bin/arduplane}"
RUNNER_BIN="${ROOT_DIR}/build/toros_gps_lock/gps_lock_sitl_runner"

if [[ ! -x "$ARDUPLANE_BIN" ]]; then
  echo "[HATA] ArduPlane SITL ikilisi erisilebilir degil: $ARDUPLANE_BIN"
  exit 1
fi

USE_GUI=0
SITL_ONLY=0
EVASIVE=0
MILD_EVASIVE=0
HSS_TEST=0
DURATION_SEC=160
EXIT_ON_PASS=1

for arg in "$@"; do
  case "$arg" in
    --gui)
      USE_GUI=1
      EVASIVE=1
      DURATION_SEC=0
      EXIT_ON_PASS=0
      ;;
    --sitl-only) SITL_ONLY=1 ;;
    --evasive) EVASIVE=1; MILD_EVASIVE=0 ;;
    --mild) EVASIVE=1; MILD_EVASIVE=1 ;;
    --no-evasive) EVASIVE=0; MILD_EVASIVE=0 ;;
    --hss) HSS_TEST=1 ;;
    *) ;;
  esac
done

PIDS=()
cleanup() {
  echo "[Temizlik] ArduPlane SITL ve Gazebo surecleri kapatiliyor..."
  for pid in "${PIDS[@]}"; do
    kill "$pid" 2>/dev/null || true
  done
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

mkdir -p /tmp/toros_sitl_plane0 /tmp/toros_sitl_plane1 "${ROOT_DIR}/logs"
rm -f /tmp/toros_sitl_plane0/eeprom.bin /tmp/toros_sitl_plane1/eeprom.bin

if [[ "$SITL_ONLY" -eq 0 ]]; then
  export GZ_SIM_RESOURCE_PATH="${ROOT_DIR}/simulation/models:${ROOT_DIR}/simulation/worlds:${GZ_SIM_RESOURCE_PATH:-/home/osman/SITL_Models/Gazebo/models:/home/osman/SITL_Models/Gazebo/worlds:/home/osman/ardupilot_gazebo/models:/home/osman/ardupilot_gazebo/worlds}"
  export GZ_SIM_SYSTEM_PLUGIN_PATH="${GZ_SIM_SYSTEM_PLUGIN_PATH:-/home/osman/ardupilot_gazebo/build}"

  GZ_FLAGS=(-r "${ROOT_DIR}/simulation/worlds/dual_vtail_runway.sdf")
  if [[ "$USE_GUI" -eq 0 ]]; then
    GZ_FLAGS=(-s "${GZ_FLAGS[@]}")
  fi

  echo "[1/4] Gazebo Harmonic baslatiliyor (dual_vtail_runway.sdf - Mini Talon V-Tail)..."
  gz sim "${GZ_FLAGS[@]}" > "${ROOT_DIR}/logs/gazebo.log" 2>&1 &
  PIDS+=($!)
  sleep 6

  echo "[2/4] Hedef V-Tail ArduPlane SITL (Instance 0, JSON/Gazebo port 9002) baslatiliyor..."
  (
    cd /tmp/toros_sitl_plane0
    "$ARDUPLANE_BIN" -S -I0 --model JSON \
      --home 41.508775,36.118335,35,0 \
      --speedup 1 \
      --defaults "${ROOT_DIR}/simulation/config/vtail_target.parm" \
      > "${ROOT_DIR}/logs/arduplane_target.log" 2>&1
  ) &
  PIDS+=($!)

  echo "[3/4] Takipci V-Tail ArduPlane SITL (Instance 1, JSON/Gazebo port 9012) baslatiliyor..."
  (
    cd /tmp/toros_sitl_plane1
    "$ARDUPLANE_BIN" -S -I1 --model JSON \
      --home 41.508775,36.118335,35,0 \
      --speedup 1 \
      --defaults "${ROOT_DIR}/simulation/config/vtail_pursuer.parm" \
      > "${ROOT_DIR}/logs/arduplane_pursuer.log" 2>&1
  ) &
  PIDS+=($!)
else
  echo "[1/3] Hedef ArduPlane SITL (Instance 0, dahili fizik) baslatiliyor..."
  (
    cd /tmp/toros_sitl_plane0
    "$ARDUPLANE_BIN" -S -I0 --model plane \
      --home 41.508775,36.118335,35,0 \
      --speedup 1 \
      --defaults "${ROOT_DIR}/simulation/config/vtail_target.parm" \
      > "${ROOT_DIR}/logs/arduplane_target.log" 2>&1
  ) &
  PIDS+=($!)

  echo "[2/3] Takipci ArduPlane SITL (Instance 1, dahili fizik) baslatiliyor..."
  (
    cd /tmp/toros_sitl_plane1
    "$ARDUPLANE_BIN" -S -I1 --model plane \
      --home 41.508190,36.118480,35,0 \
      --speedup 1 \
      --defaults "${ROOT_DIR}/simulation/config/vtail_pursuer.parm" \
      > "${ROOT_DIR}/logs/arduplane_pursuer.log" 2>&1
  ) &
  PIDS+=($!)
fi

sleep 3
RUNNER_ARGS=(
  --target-uri tcp://127.0.0.1:5760
  --pursuer-uri tcp://127.0.0.1:5770
  --target-speed 14.5
  --min-speed 12.5
  --max-speed 20.5
  --duration-sec "$DURATION_SEC"
  --csv "${ROOT_DIR}/logs/sitl_gps_lock_log.csv"
  --auto-flight
)
if [[ "$MILD_EVASIVE" -eq 1 ]]; then
  RUNNER_ARGS+=(--mild-evasive)
elif [[ "$EVASIVE" -eq 1 ]]; then
  RUNNER_ARGS+=(--evasive)
fi
if [[ "$HSS_TEST" -eq 1 ]]; then
  RUNNER_ARGS+=(--hss-test)
fi
if [[ "$EXIT_ON_PASS" -eq 1 ]]; then
  RUNNER_ARGS+=(--exit-on-pass)
fi

echo "[4/4] C++ GPS Lock SITL Runner (Mini Talon V-Tail, evasive=${EVASIVE}, hss=${HSS_TEST}, sure=${DURATION_SEC}s) baslatiliyor..."
"$RUNNER_BIN" "${RUNNER_ARGS[@]}"
