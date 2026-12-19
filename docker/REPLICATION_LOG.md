---
venue: ICRA
year: 2024
repo: multirobot-use__task_planner
url: https://github.com/multirobot-use/task_planner
commit: c69509e
paper: Optimal Task Allocation for Heterogeneous Multi-robot Teams with Battery Constraints
languages: MATLAB (run with GNU Octave 9.4)
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.m, docker/run_demo.sh, docker/octave_compat/*.m (intlinprog, optimoptions, gcp, parpool, sortrows, width)
base_image: gnuoctave/octave:9.4.0
gpu_required: "no"
data: bundled (hand-made scenarios in scripts/scenario.m) + synthetic (random discretized scenarios from scenario.m)
demo: exact MILP solved with GLPK on 21 hand-made scenarios (checked with checkSolution), MILP without recharges / without relays, heuristic v9 on the same scenarios, and heuristic v9 + planRepair on 5 random 5-robot/15-task scenarios with the short/long delay protocol of generatePlanRepairScenarios.m
run_command: docker build --progress=plain -t osrr/multirobot-use__task_planner:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void --name osrr_taskplan osrr/multirobot-use__task_planner:demo
result: partial
result_detail: "MILP (GLPK instead of intlinprog/Gurobi): 21/21 hand-made scenarios solved to optimality and verified by checkSolution (0.02-25 s each), scenario 9 optimal in 225 s; turning off recharges raises the makespan of scenario 3 from 1503 to 2402 s, turning off relays that of scenario 5 from 1225 to 1525 s; heuristic v9 plans 18/21 hand-made scenarios (same makespan within 0.1 s in 14) and 5/5 random 5r15t scenarios; planRepair repaired 7/10 delays; paper's Gurobi experiments not reproduced, 10r50t plan repair did not finish in 5 min"
fixes: intlinprog replaced by an Octave shim around the free GLPK solver (glpk() built into Octave; no Gurobi, no MATLAB licence); optimoptions, gcp/parpool stubs; sortrows(A, cols, 'descend') shim (Octave 9 rejects the 3-argument form); width() shim; demo passes Synchs/Relays as 4x0 instead of [] to planRepair (upstream indexes Synchs(3:4,:)); demo re-seeds the RNG because heuristicTaskAllocator calls rng('shuffle'); cwd set to a temp run dir because the code writes to ../mat, ../fig, ../logs; --cpus=3, single-threaded GLPK
image_size: 4.29 GB
build_minutes: 1
work_minutes: 80
date: "2026-12-19"
---

## Summary

The repository contains the MATLAB code of the ICRA 2024 paper (exact MILP formulation of heterogeneous
multi-robot task allocation with battery constraints, recharges, relays, fragmentable tasks and
synchronised coalitions) and of the T-RO 2025 follow-up (heuristic planner, plan repair after delays).
The paper is named in the README (BibTeX `calvo_icra24`, DOI 10.1109/ICRA57147.2024.10611147).
It needs MATLAB with the Optimization Toolbox (`intlinprog`), optionally Gurobi.

I ran it unchanged in GNU Octave 9.4 (`gnuoctave/octave:9.4.0`). I added small stand-ins for the missing
MATLAB functions. The most important one is `intlinprog`, which I replaced with Octave's built-in GLPK
MILP solver (free; no Gurobi or MATLAB licence). The demo solves the 21 hand-made scenarios whose MILP
has fewer than 5000 variables. All 21 were solved to optimality and every solution passed the repo's own
`checkSolution`. The demo also checks two qualitative claims with formulation variants: allowing
recharges and relays shortens the mission. Then it runs the heuristic and plan repair on random
scenarios. Result: `[demo] RESULT: PASS`.

The result is logged as **partial**. The paper's own experiments (random scenario sets solved with
Gurobi, solve times and gaps) were not reproduced. GLPK is much slower on larger instances. For example,
hand-made scenario 9 (9119 variables) took 225 s, and scenarios 12, 18 and 24 (30k-215k variables) were
not attempted. Plan repair at the T-RO scale (10 robots, 50 tasks) did not finish within 5 minutes in
Octave.

## Repository

- `src/optimalTaskAllocator.m` (MILP builder + `intlinprog`/`ga` call), `src/heuristicTaskAllocator.m`
  (heuristic versions 1-13), `src/planRepair.m`.
- `scripts/` - `scenario.m` (26 hand-made scenarios, random and discretized generators), `checkSolution.m`,
  `getVarValue.m`, `buildSolutionArray.m`, plotting (`printSolution.m`, `previewScenario.m`), dataset
  generators.
- No Dockerfile, no tests, no data (saved scenarios `../mat/*.mat` are git-ignored, not shipped).

## Steps

1. Read README and sources. The MILP is called as
   `intlinprog(f, intcon, A, b, Aeq, beq, lb, ub, x0, options)`, and `gcp` (Parallel Computing Toolbox) is
   called unless `test_flag` is set. Results go to `../mat`, `../fig` and `../logs` relative to the cwd.
2. Checked that the local `gnuoctave/octave:9.4.0` image ships `glpk()` (it does). Wrote
   `docker/octave_compat/intlinprog.m`. It stacks A (`U` rows) and Aeq (`S` rows), marks `intcon` as integer
   and calls `glpk(..., param.tmlim, presol=1)`. GLPK status 5 maps to exitflag 1 (optimal) and status 2 to
   exitflag 2 (feasible). The time limit comes from `options.MaxTime` if finite, else
   `TASK_PLANNER_MILP_TIME_LIMIT` (default 600 s). `x0` and `OutputFcn` are ignored. Also wrote
   `optimoptions` (a struct of the name/value pairs), `gcp`/`parpool` (a dummy serial pool).
3. First probe on scenarios 1, 3 and 7: optimal in under 0.1 s, and `checkSolution` returned true.
4. Full sweep of scenarios 1-26 with a 60 s limit:
   - Scenario 9 hit the time limit without an integer solution.
   - Scenario 12 hung while the matrices were being built. With 87 027 variables, Octave's loop-heavy sparse
     assembly took more than 5 minutes; the solver was never reached.
   - Variable counts per scenario were listed with `getStartLengthInformation`: 12 has 87k, 18 has 30k,
     24 has 215k and 9 has 9.1k variables. Scenario 17 errors in the upstream `getConstantScenarioValues`
     ("There are no robots to perform relays").
   - Default demo set: the 21 scenarios with fewer than 5000 variables.
5. The heuristic failed on every scenario with
   `sortrows: function called with too many inputs`. MATLAB's `sortrows(A, [1..6], 'descend')`
   (heuristicTaskAllocator.m:562) is not accepted by Octave 9. Added a `sortrows.m` shim that does stable
   per-column sorts, last key first. After this, the heuristic plans 18/21 scenarios. On 5, 9 and 25 it
   stops with the upstream message "Negative waiting time ... this algorithm can't find a valid solution".
   On 11 it fails with an index error `Te_t_nf(_,0)`.
6. `planRepair` uses `width()`, which Octave 9 lacks, so I added a shim. On a plan with no synchronisations,
   `Synchs = []` fails at planRepair.m:61 (`Synchs(3:4,:)`). MATLAB would fail the same way. The demo
   passes `zeros(4,0)` instead.
7. Part C at the T-RO scale (10 robots, 50 tasks, 3 types, discretized):
   - The heuristic plans in 6 s (300 synchronisations, 30 relays).
   - The first `planRepair` did not return within 5 min, so the demo uses 5 robots and 15 tasks
     (configurable).
   - Some repairs print the upstream "Invalid solution: infinite task coordination loop found." and return
     `result = 0`.
8. Results of Part C changed between runs. `heuristicTaskAllocator` calls `rng('shuffle')`, so the demo
   now re-seeds (`rand('state', 1000+k)`, `rand('state', 2000+k)`) before each scenario and delay draw.
   Two runs then matched exactly.
9. Added Part A2: scenario 3 with `formulation_variants_flags = [0 1 1 1]` (no recharges) and scenario 5
   with `[1 0 1 1]` (no relays). These are the cases the scenario comments describe ("If recharges are not
   allowed ... resulting in a longer makespan").
10. Extra run: scenario 9 alone with a 300 s limit. GLPK proved optimality in 225 s, makespan 1502.2 s,
    `checkSolution` = 1.
11. Dockerfile: a non-root `USER planner`, and outputs go to `tempname()` unless `TASK_PLANNER_OUT` is set.
    No eval/exec (the scenario list is parsed with `sscanf`). All runs used `--cpus=3` and
    `-e NVIDIA_VISIBLE_DEVICES=void`. GLPK and Octave are single-threaded, so there are no build jobs to
    limit (nothing is compiled).

## Result

Default run (`docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/multirobot-use__task_planner:demo`, 140 s; GLPK status lines omitted):

```
 scen   R   T  milp_st milp_ms[s]   milp_t[s]    check  heur_ms[s] heur_t[s]
    1   2   2      sol      602.4       0.074        1       602.4     0.018
    2   2   2      sol      302.4       0.041        1       302.5     0.012
    3   2   3      sol     1503.0       0.109        1      1503.0     0.022
    4   2   3      sol     1082.7       0.126        1       782.4     0.022
    5   2   2      sol     1224.7       0.194        1         NaN     0.019
    6   2   2      sol     1524.7       0.091        1      1866.6     0.011
    7   2   2      sol     1502.4       0.067        1      1502.4     0.011
    8   2   1      sol     2472.1       0.236        1      2472.1     0.023
   10   2   4      sol     1262.4       0.520        1      1262.4     0.026
   11   2   2      sol      602.4       0.048        1         NaN     0.012
   13   2   2      sol     2463.3       0.612        1      2463.3     0.015
   14   2   2      sol      902.4       0.060        1       902.5     0.011
   15   2   3      sol     1202.5       0.191        1      1202.5     0.020
   16   3   1      sol     1510.7      25.504        1      1510.7     0.060
   19   2   1      sol      602.2       0.025        1       602.2     0.007
   20   4   1      sol      602.2       0.199        1       602.2     0.012
   21   4   1      sol      902.5       0.306        1       902.5     0.012
   22   4   2      sol      903.1       9.031        1       903.1     0.018
   23   2   1      sol     1106.4       0.036        1      1026.4     0.015
   25   2   2      sol     1440.0       0.410        1         NaN     0.027
   26   2   3      sol     2100.0       0.431        1      2220.0     0.019
[demo] MILP solutions verified by checkSolution: 21/21; heuristic plans: 18/21; heuristic makespan >= MILP makespan in 15 of them

[demo] Part A2: MILP with/without recharges (scenario 3) and relays (scenario 5)
  scenario 3 complete      makespan 1503.0166 s
  scenario 3 no recharges  makespan 2402.4413 s
  scenario 5 complete      makespan 1224.6897 s
  scenario 5 no relays     makespan 1524.684 s
[demo] restricted formulations never shorter than complete one: 1

[demo] Part C: heuristic v9 + planRepair on 5 random discretized scenarios 5r15t (3 robot types)
[demo] scenario 1: heuristic makespan 10517.2 s, 24 synchronisations, 17 relays, planned in 0.44 s
  short delay   60 s on robot  1 slot  5: repaired=1, makespan 10517.2 -> 10577.2 s, 8.102 s
  long  delay  900 s on robot  4 slot  6: repaired=0, makespan 10517.2 -> NaN s, 8.148 s
...
[demo] scenario 5: heuristic makespan 13575.4 s, 98 synchronisations, 21 relays, planned in 0.68 s
  short delay   60 s on robot  2 slot  3: repaired=1, makespan 13575.4 -> 13612.4 s, 24.528 s
  long  delay 1200 s on robot  5 slot  4: repaired=1, makespan 13575.4 -> 14005.9 s, 24.589 s
[demo] heuristic plans: 5/5; plan repairs succeeded: 7/10

[demo] RESULT: PASS (21/21 MILP scenarios solved and verified; 5/5 heuristic plans 5r15t; 7/10 repairs succeeded)
```

Every GLPK call ended with status 5 (optimal). Scenario 9 alone (`TASK_PLANNER_SCENARIOS=9`, limit 300 s):
optimal, makespan 1502.2 s, 225 s, `checkSolution` = 1.

In scenarios 4 and 23 the heuristic makespan is below the MILP's. This is not a contradiction: the MILP
objective (option 1) also penalises coalition-size deviation, waiting time and used slots, so the optimum
is not the shortest schedule. Both scenarios have tasks with a soft or unspecified number of robots.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/multirobot-use__task_planner.git
cd multirobot-use__task_planner
docker build --progress=plain -t osrr/multirobot-use__task_planner:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/multirobot-use__task_planner:demo
# options: TASK_PLANNER_SCENARIOS ("1:8", "9"), TASK_PLANNER_MILP_TIME_LIMIT (s),
#          TASK_PLANNER_RANDOM_SIZE ("5 15 3"), TASK_PLANNER_RANDOM_COUNT (5), TASK_PLANNER_OUT (dir)
docker run --rm -e NVIDIA_VISIBLE_DEVICES=void -e TASK_PLANNER_SCENARIOS=9 -e TASK_PLANNER_MILP_TIME_LIMIT=300 \
    osrr/multirobot-use__task_planner:demo
```

## Limitations / notes

- **Solver swap:** the paper uses Gurobi (or MATLAB intlinprog). Here the free GLPK solver of Octave is used.
  The optimal objective values are solver-independent, but the solve times are mine and are not
  comparable with the paper. GLPK takes 225 s for the 9k-variable scenario 9 and is impractical for the
  large instances.
- The paper's evaluation (random scenario sets, solve times and optimality gaps with Gurobi) was not
  reproduced. Only the bundled hand-made scenarios and two qualitative claims (recharges and relays shorten
  the mission) were checked. Hence `partial`.
- Hand-made scenarios 12, 18 and 24 (30k-215k variables) were not run: Octave takes many minutes just to
  build the matrices. Scenario 17 errors upstream in `getConstantScenarioValues`.
- The heuristic (v9) gives no plan for hand-made scenarios 5, 9 and 25 (its own "Negative waiting time"
  check) or 11 (index error `Te_t_nf(_,0)`).
- `planRepair` at the T-RO scale (10r50t) did not finish within 5 min in Octave. It may be Octave
  slowness or a long coordination loop; this was not investigated further. On 5r15t, 3 of the 10 delays
  were not repairable, all of them long (15-20 min) delays on recharge slots (`result = 0`). In an earlier
  run with other random scenarios, `planRepair` also printed "Invalid solution: infinite task coordination
  loop found." 
- Possible upstream issues, noted as observations:
  - `planRepair` fails on a plan with no synchronisations, because `Synchs = []` (0x0) is indexed as
    `Synchs(3:4,:)` at planRepair.m:61.
  - `heuristicTaskAllocator` calls `rng('shuffle')`, which makes later random draws non-reproducible.
  - `generatePlanRepairScenarios.m` calls `initializer(...)`, which does not exist in the repo.
- The GA solver path (`ga`, Global Optimization Toolbox) and the plotting functions were not exercised.
- Octave prints `warning: ... sortrows.m shadows a core library function` at start-up; this is expected.

## Reviewer note (2026-12-19)
Verified against the run log: scenario 3 without recharges, makespan 2402.4 s; 10 repair cases, 7 repaired (the 3 failures are 900-1200 s delays); final line `[demo] RESULT: PASS (21/21 MILP scenarios solved and verified; 5/5 heuristic plans 5r15t; 7/10 repairs succeeded)`. Upstream `src/planRepair.m:61-62` indexes `Synchs(3:4,:)` and `Synchs(1:2,:)`, and `scripts/generatePlanRepairScenarios.m:52` calls `initializer()`, which no file in the repo defines (grep). Partial stands: the solver is GLPK in Octave instead of Gurobi/intlinprog, and the paper's random-scenario solve-time and gap experiments were not reproduced.
