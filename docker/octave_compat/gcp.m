function pool = gcp(varargin)
  % Octave stand-in for MATLAB's gcp (Parallel Computing Toolbox).
  % The MILP is solved serially by GLPK, so a non-empty dummy pool is returned.
  pool = struct('NumWorkers', 1);
end
