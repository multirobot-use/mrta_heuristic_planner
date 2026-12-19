function [x, fval, exitflag, output] = intlinprog(f, intcon, A, b, Aeq, beq, lb, ub, x0, options)
  % Octave stand-in for MATLAB's intlinprog, backed by GLPK (Octave's glpk()).
  % The upstream code uses intlinprog or Gurobi; this replication uses the free
  % GLPK branch-and-cut solver instead, so solve times differ from the paper.
  % x0 (initial point) and OutputFcn are ignored.
  % Time limit (seconds): options.MaxTime if finite, else env TASK_PLANNER_MILP_TIME_LIMIT
  % (default 600 s).
  if nargin < 10
    options = struct();
  end
  n = numel(f);
  c = full(f(:));
  if nargin < 3 || isempty(A),   A = sparse(0, n);  b = zeros(0, 1);  end
  if nargin < 5 || isempty(Aeq), Aeq = sparse(0, n); beq = zeros(0, 1); end
  if nargin < 7 || isempty(lb),  lb = -inf(n, 1); end
  if nargin < 8 || isempty(ub),  ub = inf(n, 1);  end
  M = [sparse(A); sparse(Aeq)];
  rhs = [full(b(:)); full(beq(:))];
  ctype = [repmat('U', 1, size(A, 1)), repmat('S', 1, size(Aeq, 1))];
  vartype = repmat('C', 1, n);
  vartype(intcon) = 'I';

  tlim = str2double(getenv('TASK_PLANNER_MILP_TIME_LIMIT'));
  if isnan(tlim) || tlim <= 0
    tlim = 600;
  end
  if isfield(options, 'MaxTime') && isfinite(options.MaxTime)
    tlim = options.MaxTime;
  end
  param = struct('msglev', 1, 'tmlim', round(1000 * tlim), 'presol', 1);
  if isfield(options, 'Display') && strcmp(options.Display, 'iter')
    param.msglev = 2;
  end

  t0 = clock();
  [xg, fg, errnum, extra] = glpk(c, M, rhs, full(lb(:)), full(ub(:)), ctype, vartype, 1, param);
  elapsed = etime(clock(), t0);
  % GLPK status: 5 optimal, 2 feasible (time limit), 3 infeasible, 6 unbounded, 1 undefined
  status = extra.status;
  output = struct('solver', 'glpk', 'status', status, 'errnum', errnum, 'time', elapsed);
  switch status
    case 5
      exitflag = 1;
    case 2
      exitflag = 2;
    case {3, 4}
      exitflag = -2;
    case 6
      exitflag = -3;
    otherwise
      exitflag = 0;
  end
  if exitflag > 0
    x = xg;
    fval = fg;
  else
    x = [];
    fval = [];
  end
  printf('[glpk] status=%d errnum=%d exitflag=%d time=%.2f s\n', status, errnum, exitflag, elapsed);
end
