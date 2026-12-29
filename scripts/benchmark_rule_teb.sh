#!/usr/bin/env bash
# Source scripts/setup_env.sh after building the workspace.
set -eo pipefail
if [[ $# -ne 1 ]]; then
    echo "Usage: bash scripts/benchmark_rule_teb.sh NEW_RESULTS_DIR" >&2
    exit 2
fi
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
out="$1"
mkdir -- "$out" # Do not mix previous results with a new batch.
trial() {
    local mode=$1 situation=$2 run=$3
    shift 3
    python3 "$here/dynamic_crossing.py" "$mode" "$out/${mode}_${situation}_${run}" \
        --long --scenario "$situation" --timeout 45 "$@"
}
# Run sequentially so only one simulator competes for CPU at a time.
for run in 1 2 3; do
    args=()
    if [[ $run == 2 ]]; then args+=(--mirror); fi
    if [[ $run == 3 ]]; then args+=(--speed 0.18); fi
    for situation in cross stop; do
        for mode in teb clearance rule; do
            trial "$mode" "$situation" "$run" "${args[@]}"
        done
    done
done
trial rule clear 1
python3 "$here/compare_rule_teb.py" "$out"
