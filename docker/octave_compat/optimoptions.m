function opts = optimoptions(solver, varargin)
  % Minimal Octave stand-in for MATLAB's optimoptions (Optimization Toolbox).
  % Stores the name/value pairs in a struct; only the fields read by the
  % intlinprog shim in this folder (Display, MaxTime) have any effect.
  opts = struct('Solver', solver);
  for k = 1:2:numel(varargin)
    opts.(varargin{k}) = varargin{k + 1};
  end
end
