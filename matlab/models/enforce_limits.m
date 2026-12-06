function q = enforce_limits(q, p)
% ENFORCE_LIMITS  Sature [q1 q2] (Nx2, rad) entre p.qmin et p.qmax.
    if nargin < 2, p = finger_params(); end
    q = reshape(q, [], 2);
    q = min(max(q, p.qmin), p.qmax);
end