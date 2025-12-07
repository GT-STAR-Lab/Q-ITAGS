#!/usr/bin/env bash

# ====== CONFIGURE THESE ======
#PROJECT_ROOT="/home/jliu3103/projects/quality-optimized-mrta"
PROJECT_ROOT="/tmp/quality-optimized-mrta"
cd "$PROJECT_ROOT"

EXECUTABLE="${PROJECT_ROOT}/cmake-build-debug-q-itags/executables/itags"
BASE_PROBLEM_DIR="${PROJECT_ROOT}/data/problem_inputs/itags/ijrr_updated"
BASE_RESULTS_DIR="${PROJECT_ROOT}/results_retrained_03"
BASE_MODEL_DIR="${PROJECT_ROOT}/models_retrain"
METHODS=("exact" "box" "convex_hull" "none")
# =============================


for method in "${METHODS[@]}"; do
    echo "==========================================="
    echo "Running method: ${method}"
    echo "==========================================="

    for instance_idx in {0..29}; do
        PROBLEM_INPUT="${BASE_PROBLEM_DIR}/robocup_${method}_${instance_idx}.json"
        echo "==============================="
        echo "Running instance ${instance_idx}"

        for model_idx in {1..5}; do
            OUTPUT="${BASE_RESULTS_DIR}/robocup_output_${method}_${instance_idx}_${model_idx}.json"

            if ! "${EXECUTABLE}" \
                  --problem-input "${PROBLEM_INPUT}" \
                  --output "${OUTPUT}" \
                  --model-dir "${BASE_MODEL_DIR}" \
                  --model-index "${model_idx}"
      #            > /dev/null 2>&1
            then
                echo "Instance ${instance_idx} with method ${method} and model ${model_idx} failed! "
                sleep 90
                continue
            fi
            echo "Instance ${instance_idx} with model ${model_idx} finished successfully!"
            sleep 90
        done

    done

done

echo "All batch runs completed."