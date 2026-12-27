function r_new = step_det(r, Omega, dw, p, Ts)
% STEP_DET  Deterministic (unconditional) state update for predictor/open-loop.
%   r_new = step_det(r, Omega, dw, p, Ts)

p_det = p;
p_det.eta = 0;
r_new = step_cond(r, Omega, dw, 0, p_det, Ts);
end
