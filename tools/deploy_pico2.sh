#!/usr/bin/env bash
# Copy the ProtoCore v2 bench suite onto a Raspberry Pi Pico 2 running MicroPython and
# optionally run it.
#
#   tools/deploy_pico2.sh                     copy the four files only
#   tools/deploy_pico2.sh --stage 1           copy, then run stage 1 (1|2|3|4|all)
#   tools/deploy_pico2.sh --stage all --no-copy --port /dev/ttyACM0
#
#   --alt-pins uses GP16..19 for uio0..3 and GP12..15 for uio4..7
# Files: isa_constants.py, rp2350_driver.py, bench_firmware.py, bench_suite.py (to the
# board's root). The exit status is the bench result (0 = every check passed).
# Requires mpremote (pip install mpremote); MPREMOTE overrides the command.
set -euo pipefail

here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
mpremote=${MPREMOTE:-mpremote}
files=(isa_constants.py rp2350_driver.py bench_firmware.py bench_suite.py)
stage=""
port=""
copy=1
alt_pins=0

usage() {
  sed -n '2,12p' "$0" | sed 's/^# \{0,1\}//'
  exit "${1:-0}"
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --stage) stage=${2:?--stage needs 1, 2, 3, 4 or all}; shift 2 ;;
    --port) port=${2:?--port needs a device}; shift 2 ;;
    --no-copy) copy=0; shift ;;
    --alt-pins) alt_pins=1; shift ;;
    -h|--help) usage 0 ;;
    *) echo "unknown argument: $1" >&2; usage 2 ;;
  esac
done

case "$stage" in
  ""|all|1|2|3|4) ;;
  *) echo "--stage must be 1, 2, 3, 4 or all (got '$stage')" >&2; exit 2 ;;
esac

if ! command -v "$mpremote" >/dev/null 2>&1; then
  echo "mpremote not found: pip install mpremote (or set MPREMOTE)" >&2
  exit 1
fi

# The board only gets pre-assembled firmware: refuse a stale image.
python3 "$here/gen_bench_firmware.py" --check

connect=()
if [[ -n "$port" ]]; then
  connect=(connect "$port")
fi

if [[ $copy -eq 1 ]]; then
  args=("${connect[@]}")
  for f in "${files[@]}"; do
    [[ ${#args[@]} -gt ${#connect[@]} ]] && args+=(+)
    args+=(fs cp "$here/$f" ":$f")
  done
  "$mpremote" "${args[@]}"
  echo "copied ${files[*]}"
fi

if [[ -n "$stage" ]]; then
  if [[ "$stage" == all ]]; then
    call="ok = bench_suite.run_all()"
  else
    call="ok = bench_suite.STAGES['$stage']().passed"
  fi
  alt_call=""
  if [[ $alt_pins -eq 1 ]]; then
    alt_call="bench_suite.use_alt_pins()"
  fi
  # soft-reset so the freshly copied modules are imported, not cached ones
  # (a remote exception makes mpremote exit non-zero; sys.exit() would soft-reset instead)
  "$mpremote" "${connect[@]}" soft-reset + exec "import bench_suite
$alt_call
$call
if not ok:
    raise RuntimeError('ProtoCore bench: stage $stage FAILED')"
fi
