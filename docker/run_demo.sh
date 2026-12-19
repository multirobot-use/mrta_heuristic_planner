#!/bin/bash
# Run the headless task_planner demo under GNU Octave.
set -euo pipefail
ROOT="${TASK_PLANNER_ROOT:-/opt/task_planner}"
octave-cli --no-gui --quiet --eval "addpath(genpath('${ROOT}/src')); addpath(genpath('${ROOT}/scripts')); addpath('${ROOT}/docker/octave_compat'); run('${ROOT}/docker/run_demo.m');"
