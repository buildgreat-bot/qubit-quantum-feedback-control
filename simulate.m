function out = simulate(P_true, P_nom, sim, dW, mode, ctrl, opts)
% SIMULATE  Closed-loop or open-loop quantum feedback simulation.
%   out = simulate(P_true, P_nom, sim, dW, mode, ctrl, opts)
%   mode: 'open' | 'pll' | 'lqi'

if nargin < 6 || isempty(ctrl)
    ctrl = struct();
end
if nargin < 7 || isempty(opts)
    opts = struct();
end
no_predictor  = isfield(opts, 'no_predictor')  && opts.no_predictor;
no_integrator = isfield(opts, 'no_integrator') && opts.no_integrator;
bang          = isfield(opts, 'bang')          && opts.bang;

[K, M] = size(dW);
Ts = sim.Ts;
N_true = round(P_true.tau / Ts);
N_nom  = round(P_nom.tau  / Ts);

alpha_true = exp(-2 * pi * P_true.fc * Ts);
alpha_nom  = exp(-2 * pi * P_nom.fc  * Ts);

kM_true = sqrt(2 * P_true.eta * P_true.Gphi);
kM_nom  = sqrt(2 * P_nom.eta  * P_nom.Gphi);

Omega0 = P_nom.Omega0;
u_max  = sim.u_max;

r = repmat(sim.r0, 1, M);
a = zeros(1, M);

dy_hist = zeros(K, M);
u_hist  = zeros(K, M);
a_hist  = zeros(K, M);
r_true  = zeros(1 + 2, K, M);

is_pll = strcmpi(mode, 'pll');
is_lqi = strcmpi(mode, 'lqi');

if is_pll
    H0 = (1 - alpha_nom) / (1 - alpha_nom * exp(-1i * Omega0 * Ts));
    lag = -angle(H0);
    H0_abs = abs(H0);
    I_lpf = zeros(1, M);
end

if is_lqi
    r_hat = repmat(sim.r0, 1, M);
    a_hat = zeros(1, M);
    q     = zeros(1, M);
    r_hat_hist  = zeros(1 + 2, K, M);
    r_hat_hist(:, 1, :) = r_hat;
    r_pred_hist = zeros(1 + 2, K, M);
    e_hist      = zeros(K, M);
end

for k = 0:(K - 1)
    idx = k + 1;
    r_true(:, idx, :) = r;

    % Readout at step k (from z_k before update)
    dy_k = kM_true * r(1 + 2, :) * Ts + dW(idx, :);
    dy_hist(idx, :) = dy_k;

    % Delayed sample indices
    jt = k - N_true - 1;
    jb = k - N_nom  - 1;

    if is_pll
        if jt >= 0 && jb >= 0
            I_lpf = alpha_nom * I_lpf + (1 - alpha_nom) * (dy_hist(jt + 1, :) / Ts);
            u_raw = ctrl.F * Omega0 * (2 / (kM_nom * H0_abs)) * I_lpf * sin(Omega0 * jb * Ts - lag);
            u_k = min(max(u_raw, -u_max), u_max);
        else
            u_k = zeros(1, M);
        end
    elseif is_lqi
        % 7.1 Filter (when jb >= 0), advance rho_hat from jb to jb + 1
        if jb >= 0
            if jt >= 0
                r_hat = step_cond(r_hat, Omega0 + a_hat, 0, dy_hist(jt + 1, :), P_nom, Ts);
            else
                r_hat = step_det(r_hat, Omega0 + a_hat, 0, P_nom, Ts);
            end
            a_hat = alpha_nom * a_hat + (1 - alpha_nom) * u_hist(jb + 1, :);
            r_hat_hist(:, jb + 2, :) = r_hat;
        end

        % 7.2 Predictor
        p  = r_hat;
        ap = a_hat;
        if ~no_predictor
            m_start = max(k - N_nom, 0);
            for m = m_start:(k - 1)
                p  = step_det(p, Omega0 + ap, 0, P_nom, Ts);
                ap = alpha_nom * ap + (1 - alpha_nom) * u_hist(m + 1, :);
            end
        end
        r_pred_hist(:, idx, :) = p;

        % 7.3 Phase error from p and t_k
        theta_p = atan2(-p(2, :), p(1 + 2, :));
        e_raw = theta_p - Omega0 * (k * Ts);
        e = atan2(sin(e_raw), cos(e_raw));
        e_hist(idx, :) = e;

        % 7.4 Control law + saturation
        if bang
            raw = -u_max * sign(e);
            u_k = raw;
        else
            raw = -(ctrl.Kg(1) * e + ctrl.Kg(2) * ap + ctrl.Kg(1 + 2) * q);
            u_k = min(max(raw, -u_max), u_max);
        end

        % 7.5 Anti-windup (conditional integration)
        if ~no_integrator
            cond_aw = (abs(raw) <= u_max) | (raw .* (-ctrl.Kg(1 + 2) * e) < 0);
            q = q + Ts * (e .* cond_aw);
        end
    else
        % Open loop
        u_k = zeros(1, M);
    end

    u_hist(idx, :) = u_k;
    a_hist(idx, :) = a;

    % Plant update over step k -> k + 1
    Omega_k = (1 + P_true.eps) * (Omega0 + a);
    r = step_cond(r, Omega_k, P_true.dw, dy_k, P_true, Ts);
    a = alpha_true * a + (1 - alpha_true) * u_k;
end

out = struct();
out.r_true = r_true;
out.u      = u_hist;
out.a      = a_hist;
out.dy     = dy_hist;
out.mode   = mode;
if is_lqi
    out.r_hat  = r_hat_hist;
    out.r_pred = r_pred_hist;
    out.e      = e_hist;
end
end
