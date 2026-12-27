function m = metrics(sim_out, cfg, P_nom)
% METRICS  Compute per-run metrics and 95% CIs over t_k >= t_skip.
%   m = metrics(sim_out, cfg, P_nom)

if nargin < 3
    P_nom = cfg.P_nom;
end

Ts = cfg.sim.Ts;
Omega0 = P_nom.Omega0;
N_nom = round(P_nom.tau / Ts);
[~, K, M] = size(sim_out.r_true);

k_skip = round(cfg.sim.t_skip / Ts);
idx_range = (k_skip + 1):K;
n_pts = length(idx_range);

t_vec = (0:(K - 1)) * Ts;
r_ref = [zeros(1, K); -sin(Omega0 * t_vec); cos(Omega0 * t_vec)];

% Synchronization efficiency D and target fidelity F_target
dot_prod = reshape(sum(sim_out.r_true(:, idx_range, :) .* r_ref(:, idx_range), 1), n_pts, M);
D_runs        = mean(dot_prod, 1);
F_target_runs = mean((1 + dot_prod) / 2, 1);

% Phase error RMS and transverse coherence r_yz
y_sub = reshape(sim_out.r_true(2, idx_range, :), n_pts, M);
z_sub = reshape(sim_out.r_true(1 + 2, idx_range, :), n_pts, M);
theta_true = atan2(-y_sub, z_sub);
e_diff = theta_true - (Omega0 * t_vec(idx_range))';
e_wrap = atan2(sin(e_diff), cos(e_diff));
e_rms_runs = sqrt(mean(e_wrap.^2, 1));
r_yz_runs  = mean(sqrt(y_sub.^2 + z_sub.^2), 1);

% Control effort Ju
Ju_runs = sum(sim_out.u(idx_range, :).^2, 1) * Ts;

m = struct();
m.D_runs        = D_runs;
m.F_target_runs = F_target_runs;
m.e_rms_runs    = e_rms_runs;
m.r_yz_runs     = r_yz_runs;
m.Ju_runs       = Ju_runs;

ci_factor = cfg.sim.ci_z / sqrt(M);
m.D_mean        = mean(D_runs);
m.D_ci          = ci_factor * std(D_runs);
m.F_target_mean = mean(F_target_runs);
m.F_target_ci   = ci_factor * std(F_target_runs);
m.e_rms_mean    = mean(e_rms_runs);
m.e_rms_ci      = ci_factor * std(e_rms_runs);
m.r_yz_mean     = mean(r_yz_runs);
m.r_yz_ci       = ci_factor * std(r_yz_runs);
m.Ju_mean       = mean(Ju_runs);
m.Ju_ci         = ci_factor * std(Ju_runs);

% Estimator and predictor fidelities (B only)
if isfield(sim_out, 'r_hat')
    idx_est = (k_skip + 1):(K - N_nom);
    F_est_runs = bloch_fidelity(sim_out.r_hat(:, idx_est, :), sim_out.r_true(:, idx_est, :));
    m.F_est_runs = F_est_runs;
    m.F_est_mean = mean(F_est_runs);
    m.F_est_ci   = ci_factor * std(F_est_runs);

    F_pred_runs = bloch_fidelity(sim_out.r_pred(:, idx_range, :), sim_out.r_true(:, idx_range, :));
    m.F_pred_runs = F_pred_runs;
    m.F_pred_mean = mean(F_pred_runs);
    m.F_pred_ci   = ci_factor * std(F_pred_runs);
end
end

function F_runs = bloch_fidelity(ra, rb)
[~, n_pts, M] = size(ra);
dot_ab = reshape(sum(ra .* rb, 1), n_pts, M);
na2 = reshape(sum(ra.^2, 1), n_pts, M);
nb2 = reshape(sum(rb.^2, 1), n_pts, M);
F_mat = (1 + dot_ab + sqrt(max(0, 1 - na2) .* max(0, 1 - nb2))) / 2;
F_runs = mean(F_mat, 1);
end
