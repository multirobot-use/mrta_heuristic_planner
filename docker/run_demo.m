% Headless demo for multirobot-use/task_planner under GNU Octave.
%  Part A: exact MILP (optimalTaskAllocator) on the hand-made scenarios of
%          scripts/scenario.m, solved with GLPK (stand-in for intlinprog/Gurobi),
%          each solution checked with checkSolution().
%  Part B: heuristic planner (heuristicTaskAllocator, version 9) on the same
%          scenarios, makespan compared with the MILP one.
%  Part C: heuristic on random scenarios plus planRepair() after delays.
% Environment: TASK_PLANNER_SCENARIOS (e.g. "1:10" or "1 3 7"), TASK_PLANNER_MILP_TIME_LIMIT (s),
%              TASK_PLANNER_RANDOM_SIZE (default "5 15 3"), TASK_PLANNER_RANDOM_COUNT
%              (default 5), TASK_PLANNER_OUT (output dir).
more off;

function v = eval_range(s)
  % parse "a:b" or a space/comma separated list without eval()
  p = strsplit(strtrim(s), ':');
  if numel(p) == 2
    v = str2double(p{1}):str2double(p{2});
  else
    v = sscanf(strrep(s, ',', ' '), '%d')';
  end
end

warning('off', 'all');
tic;

out_dir = getenv('TASK_PLANNER_OUT');
if isempty(out_dir)
  out_dir = tempname();
end
run_dir = fullfile(out_dir, 'run');
if ~exist(run_dir, 'dir')
  mkdir(run_dir);
end
% The upstream code writes to ../mat, ../fig, ../logs relative to the cwd.
cd(run_dir);

scen_str = getenv('TASK_PLANNER_SCENARIOS');
if isempty(scen_str)
  % hand-made scenarios whose MILP has < 5000 decision variables (9, 12, 18, 24
  % have 9k-215k variables; 17 is rejected by getConstantScenarioValues upstream)
  scen_str = '1 2 3 4 5 6 7 8 10 11 13 14 15 16 19 20 21 22 23 25 26';
end
scenarios = eval_range(scen_str);
size_str = getenv('TASK_PLANNER_RANDOM_SIZE');
if isempty(size_str)
  size_str = '5 15 3';
end
rnd_size = sscanf(size_str, '%d')';
n_rnd = str2double(getenv('TASK_PLANNER_RANDOM_COUNT'));
if isnan(n_rnd)
  n_rnd = 5;
end


n_ok = 0; n_fail = 0; n_cmp = 0; n_heur = 0;
printf('\n[demo] Part A+B: MILP (GLPK) vs heuristic v9 on hand-made scenarios %s\n', scen_str);
printf('%5s %3s %3s %8s %10s %11s %8s %11s %9s\n', 'scen', 'R', 'T', 'milp_st', 'milp_ms[s]', 'milp_t[s]', 'check', 'heur_ms[s]', 'heur_t[s]');
for s = scenarios
  [Ag, Ta] = scenario(s);
  t0 = toc;
  [sol, fval] = optimalTaskAllocator(s, sprintf('scen%d', s), [], 1, [], [1 0 0 0 0 0 0 0 0], 4);
  t_milp = toc - t0;
  if isempty(sol)
    st = 'none'; ms = NaN; ok = false;
  else
    st = 'sol';
    ms = getVarValue(sol, Ag, Ta, 'z');
    ok = checkSolution(sol, Ag, Ta);
  end
  t0 = toc;
  try
    [hA, hT] = heuristicTaskAllocator(Ag, Ta, [], 9);
    hms = max(arrayfun(@(a) a.tfin_s(end), hA));
    n_heur = n_heur + 1;
  catch err
    hms = NaN;
    printf('  heuristic gave no plan for scenario %d: %s\n', s, err.message);
  end
  t_heur = toc - t0;
  printf('%5d %3d %3d %8s %10.1f %11.3f %8d %11.1f %9.3f\n', s, numel(Ag), numel(Ta) - 1, st, ms, t_milp, ok, hms, t_heur);
  if ok
    n_ok = n_ok + 1;
    if ~isnan(hms) && hms + 1e-3 >= ms
      n_cmp = n_cmp + 1;
    end
  else
    n_fail = n_fail + 1;
  end
end
printf('[demo] MILP solutions verified by checkSolution: %d/%d; heuristic plans: %d/%d; heuristic makespan >= MILP makespan in %d of them\n', ...
       n_ok, numel(scenarios), n_heur, numel(scenarios), n_cmp);

% Part A2: formulation variants (paper claim: recharges and relays shorten missions)
printf('\n[demo] Part A2: MILP with/without recharges (scenario 3) and relays (scenario 5)\n');
variant_ok = true;
variants = {3, [1 1 1 1], 'complete'; 3, [0 1 1 1], 'no recharges'; ...
            5, [1 1 1 1], 'complete'; 5, [1 0 1 1], 'no relays'};
vms = NaN(1, rows(variants));
for k = 1:rows(variants)
  s = variants{k, 1};
  [Ag, Ta] = scenario(s);
  [sol, ~] = optimalTaskAllocator(s, sprintf('var%d', k), [], 1, variants{k, 2}, [1 0 0 0 0 0 0 0 0], 4);
  if ~isempty(sol)
    vms(k) = getVarValue(sol, Ag, Ta, 'z');
  end
  printf('  scenario %d %-13s makespan %s s\n', s, variants{k, 3}, num2str(vms(k)));
end
% a restricted formulation must not beat the complete one; NaN = infeasible
for k = [1 3]
  if isnan(vms(k)) || (~isnan(vms(k + 1)) && vms(k + 1) + 1e-3 < vms(k))
    variant_ok = false;
  end
end
printf('[demo] restricted formulations never shorter than complete one: %d\n', variant_ok);

printf('\n[demo] Part C: heuristic v9 + planRepair on %d random discretized scenarios %dr%dt (%d robot types)\n', n_rnd, rnd_size);
% Delay protocol of scripts/generatePlanRepairScenarios.m: one short delay
% (0.5/1/2 min) on a random slot and one long delay (10/15/20 min) on a
% recharge slot of a random robot.
short_delays = [0.5 1 2] * 60;
long_delays = [10 15 20] * 60;
n_rep = 0; n_rep_try = 0; n_plans = 0;
for k = 1:n_rnd
  % heuristicTaskAllocator calls rng('shuffle'), so re-seed for reproducible scenarios/delays
  rand('state', 1000 + k);
  [Ag, Ta] = scenario(rnd_size(1), rnd_size(2), rnd_size(3), 1);
  t0 = toc;
  try
    [hA, hT, Synchs, Relays] = heuristicTaskAllocator(Ag, Ta, [], 9);
  catch err
    printf('[demo] scenario %d: heuristic gave no plan (%s)\n', k, err.message);
    continue;
  end
  t_heur = toc - t0;
  n_plans = n_plans + 1;
  % planRepair indexes Synchs(3:4,:) / Relays(3:4,:): give empty lists 4 rows
  if isempty(Synchs), Synchs = zeros(4, 0); end
  if isempty(Relays), Relays = zeros(4, 0); end
  ms0 = max(arrayfun(@(a) a.tfin_s(end), hA));
  printf('[demo] scenario %d: heuristic makespan %.1f s, %d synchronisations, %d relays, planned in %.2f s\n', ...
         k, ms0, size(Synchs, 2), size(Relays, 2), t_heur);
  rand('state', 2000 + k);
  for kind = 1:2
    if kind == 1
      d = short_delays(randi(numel(short_delays)));
      r = randi(numel(hA));
      if numel(hA(r).queue) < 2, continue; end
      sl = randi(numel(hA(r).queue) - 1);
      label = 'short';
    else
      d = long_delays(randi(numel(long_delays)));
      r = randi(numel(hA));
      rs = find(hA(r).queue(2:end) == 1);
      if isempty(rs), continue; end
      sl = rs(randi(numel(rs)));
      label = 'long';
    end
    t0 = toc;
    try
      [rA, ~, res] = planRepair(hA, hT, Synchs, Relays, [d r sl]);
    catch err
      res = false;
      printf('  planRepair error: %s\n', err.message);
    end
    t_rep = toc - t0;
    n_rep_try = n_rep_try + 1;
    if res
      n_rep = n_rep + 1;
      ms1 = max(arrayfun(@(a) a.tfin_s(end), rA));
    else
      ms1 = NaN;
    end
    printf('  %-5s delay %4d s on robot %2d slot %2d: repaired=%d, makespan %.1f -> %.1f s, %.3f s\n', ...
           label, d, r, sl, res, ms0, ms1, t_rep);
  end
end
printf('[demo] heuristic plans: %d/%d; plan repairs succeeded: %d/%d\n', n_plans, n_rnd, n_rep, n_rep_try);

if n_ok == numel(scenarios) && variant_ok && n_plans > 0 && n_rep_try > 0
  printf('\n[demo] RESULT: PASS (%d/%d MILP scenarios solved and verified; %d/%d heuristic plans %dr%dt; %d/%d repairs succeeded)\n', ...
         n_ok, numel(scenarios), n_plans, n_rnd, rnd_size(1), rnd_size(2), n_rep, n_rep_try);
else
  printf('\n[demo] RESULT: FAIL (%d/%d MILP scenarios verified)\n', n_ok, numel(scenarios));
end
