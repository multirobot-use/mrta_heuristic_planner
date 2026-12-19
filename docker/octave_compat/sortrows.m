function [B, idx] = sortrows(A, c, direction)
  % Octave stand-in for MATLAB's sortrows(A, column, direction) syntax
  % ('ascend'/'descend' as third argument), which Octave 9's sortrows rejects.
  % Numeric matrices only; uses stable sorts, last key first, like MATLAB.
  if nargin < 2 || isempty(c)
    c = 1:columns(A);
  end
  if nargin == 3 && strcmpi(direction, 'descend')
    c = -abs(c);
  end
  idx = (1:rows(A))';
  for k = numel(c):-1:1
    if c(k) > 0
      mode = 'ascend';
    else
      mode = 'descend';
    end
    [~, p] = sort(A(idx, abs(c(k))), mode);
    idx = idx(p);
  end
  B = A(idx, :);
end
