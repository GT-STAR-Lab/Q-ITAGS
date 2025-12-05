#!/usr/bin/env bash

# ====== CONFIGURE THESE ======
#PROJECT_ROOT="/home/jliu3103/projects/quality-optimized-mrta"
PROJECT_ROOT="/tmp/quality-optimized-mrta"
cd "$PROJECT_ROOT"

EXECUTABLE="${PROJECT_ROOT}/cmake-build-debug-q-itags/executables/itags"
BASE_PROBLEM_DIR="${PROJECT_ROOT}/data/problem_inputs/itags/ijrr_updated"
BASE_RESULTS_DIR="${PROJECT_ROOT}/results_test"
MODEL_DIR="models"
METHODS=("exact" "box" "convex_hull" "none")
# =============================


for method in "${METHODS[@]}"; do
    echo "==========================================="
    echo "Running method: ${method}"
    echo "==========================================="

    for i in {0..1}; do
        PROBLEM_INPUT="${BASE_PROBLEM_DIR}/robocup_${method}_${i}.json"
        OUTPUT="${BASE_RESULTS_DIR}/robocup_output_${method}_${i}.json"

        echo "==============================="
        echo "Running instance ${i}"
#
#        if [[ ! -f "${PROBLEM_INPUT}" ]]; then
#            echo "WARNING: Problem input not found: ${PROBLEM_INPUT}, skipping." >&2
#            continue
#        fi

        if ! "${EXECUTABLE}" \
            --problem-input "${PROBLEM_INPUT}" \
            --output "${OUTPUT}" \
            --model-dir "${MODEL_DIR}"
#            > /dev/null 2>&1
        then
          echo "Instance ${i} with method ${method} failed! "
          sleep 30
          continue
        fi

        echo "Instance ${i} finished successfully! "
        sleep 30
    done
done

echo "All batch runs completed."