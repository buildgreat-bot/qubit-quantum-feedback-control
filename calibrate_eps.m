function [eps_hat, ll_vec, eps_grid] = calibrate_eps(P_true, cfg)
% CALIBRATE_EPS  Estimate plant Rabi gain mismatch eps from open-loop shots.
%   [eps_hat, ll_vec, eps_grid] = calibrate_eps(P_true, cfg)
%   Runs cfg.cal.M open-loop shots of length cfg.sim.T (u = 0) with seed
%   cfg.cal.seed, then evaluates a bank of step_cond filters over
%   cfg.cal.eps_grid using the continuous-measurement log-likelihood
%   sum(h*dy - h^2*Ts/2), and refines the peak with a 3-point parabolic fit.

if nargin < 2
    cfg = config();
end

Ts = cfg.sim.Ts;
K  = cfg.sim.K;
M  = cfg.cal.M;

% 1. Generate open-loop measurement records (u = 0)
dW_cal = make_noise(cfg.cal.seed, K, M, Ts);
out_ol = simulate(P_true, cfg.P_nom, cfg.sim, dW_cal, 'open');
dy     = out_ol.dy;  % K x M

% 2. Bank of step_cond filters over eps_grid
eps_grid = cfg.cal.eps_grid;
n_grid   = length(eps_grid);
ll_vec   = zeros(1, n_grid);
kM_nom   = sqrt(2 * cfg.P_nom.eta * cfg.P_nom.Gphi);
half     = 1 / 2;

for g = 1:n_grid
    eps_c = eps_grid(g);
    Om_c  = (1 + eps_c) * cfg.P_nom.Omega0;
    r_hat = repmat(cfg.sim.r0, 1, M);
    ll    = 0;
    for k = 1:K
        h    = kM_nom * r_hat(1 + 2, :);
        dy_k = dy(k, :);
        ll   = ll + sum(h .* dy_k - (h.^2) * Ts * half);
        r_hat = step_cond(r_hat, Om_c, 0, dy_k, cfg.P_nom, Ts);
    end
    ll_vec(g) = ll;
end

% 3. Parabolic peak interpolation
[~, idx_max] = max(ll_vec);
if idx_max > 1 && idx_max < n_grid
    y1 = ll_vec(idx_max - 1);
    y2 = ll_vec(idx_max);
    y3 = ll_vec(idx_max + 1);
    denom = y1 - 2 * y2 + y3;
    if denom < 0
        d_eps = eps_grid(2) - eps_grid(1);
        delta = half * (y1 - y3) / denom;
        eps_hat = eps_grid(idx_max) + delta * d_eps;
    else
        eps_hat = eps_grid(idx_max);
    end
else
    eps_hat = eps_grid(idx_max);
end
end
