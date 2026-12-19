function pool = parpool(varargin)
  % Octave stand-in for MATLAB's parpool: serial execution only.
  pool = gcp();
end
