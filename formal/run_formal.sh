#!/usr/bin/env bash
set -euo pipefail

cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
export PATH="$PATH:${OSS_CAD_SUITE:-$HOME/.local/opt/oss-cad-suite}/bin"
mkdir -p runs
shopt -s nullglob
configs=( *.sby )
if (( ${#configs[@]} == 0 )); then
    printf 'No SymbiYosys configurations found.\n' >&2
    exit 1
fi

failed=0
printf '%-22s %-14s %-8s %8s %8s %6s\n' SUITE TASK STATUS SOLVER WALL COVERS
for config in "${configs[@]}"; do
    suite=${config%.sby}
    tasks=$(sby --dumptasks "$config")
    for task in $tasks; do
        work="runs/${suite}_${task}"
        log="${work}.log"
        if ! sby -f -d "$work" "$config" "$task" >"$log" 2>&1; then
            failed=1
        fi
        status=ERROR
        if [[ -s "$work/status" ]]; then
            read -r status _ <"$work/status"
        fi
        if [[ "$status" != PASS ]]; then
            failed=1
        fi
        wall=$(awk '/Elapsed clock time/ {print $(NF-1)}' "$log")
        solver=$(awk '/engine_[0-9]+(\.(basecase|induction))?:.*Status:/ {print $(NF-2)}' \
            "$log" | sort | tail -1)
        covers=$(awk '/engine_[0-9]+:.*Reached cover statement/ {hits++} END {print hits+0}' "$log")
        printf '%-22s %-14s %-8s %8s %8s %6s\n' "$suite" "$task" "$status" "${solver:--}" "${wall:--}" "$covers"
        awk '/engine_[0-9]+:.*Reached cover statement/ {
            for (i=1; i<=NF; ++i) {
                if ($i == "step") {
                    printf "  step %-3s %s\n", $(i+1), $NF
                    break
                }
            }
        }' "$log"
        if [[ "$status" != PASS ]]; then
            tail -20 "$log" >&2
        fi
    done
done
printf 'Logs and witnesses are in formal/runs/.\n'
exit "$failed"
