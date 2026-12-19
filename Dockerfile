# Headless Octave replication of multirobot-use/task_planner
# (Calvo & Capitan, "Optimal Task Allocation for Heterogeneous Multi-robot Teams
#  with Battery Constraints", ICRA 2024; T-RO 2025 heuristic + plan repair).
#
# MATLAB is replaced by GNU Octave 9.4; MATLAB's intlinprog/Gurobi MILP solver is
# replaced by the free GLPK solver bundled with Octave (docker/octave_compat/).
# CPU only, no licence needed.
#
# Build:
#   docker build -t osrr/multirobot-use__task_planner:demo .
# Run the default demo (MILP on 21 small hand-made scenarios + heuristic + plan repair):
#   docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/multirobot-use__task_planner:demo
# Options (environment variables):
#   TASK_PLANNER_SCENARIOS        hand-made scenario ids, "1:8" or "1 3 7" (default: the 21 with < 5000 MILP variables)
#   TASK_PLANNER_MILP_TIME_LIMIT  GLPK time limit per MILP in seconds (default 600)
#   TASK_PLANNER_RANDOM_SIZE      "robots tasks types" of the random scenarios (default "5 15 3")
#   TASK_PLANNER_RANDOM_COUNT     number of random scenarios for heuristic + planRepair (default 5)
#   TASK_PLANNER_OUT              output directory (default: a fresh temp directory)
FROM gnuoctave/octave:9.4.0

COPY src /opt/task_planner/src
COPY scripts /opt/task_planner/scripts
COPY docker/octave_compat /opt/task_planner/docker/octave_compat
COPY docker/run_demo.m docker/run_demo.sh /opt/task_planner/docker/

RUN chmod 0755 /opt/task_planner/docker/run_demo.sh \
 && useradd --create-home --uid 10001 planner

ENV TASK_PLANNER_MILP_TIME_LIMIT=600
USER planner
WORKDIR /home/planner
CMD ["/opt/task_planner/docker/run_demo.sh"]
