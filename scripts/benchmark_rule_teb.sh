#!/usr/bin/env bash
# Source scripts/setup_env.sh after building the workspace.
set -eo pipefail
if [[ $# -lt 1 || $# -gt 2 ]]; then
    echo "Usage: bash scripts/benchmark_rule_teb.sh NEW_RESULTS_DIR [GUIDE_ACTOR.npz]" >&2
    exit 2
fi
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
out="$1"
model="${2:-}"
if [[ -n "$model" ]]; then
    python3 -c 'from teb_guidance.learned import GuideActor; import sys; print(GuideActor(sys.argv[1]).digest)' "$model"
fi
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
        if [[ -n "$model" ]]; then
            trial td3-teb "$situation" "$run" "${args[@]}" --guide-model "$model"
        fi
    done
done
trial rule clear 1
if [[ -n "$model" ]]; then
    trial td3-teb clear 1 --guide-model "$model"
fi
python3 "$here/compare_rule_teb.py" "$out"
