function run_experiments()
% RUN_EXPERIMENTS  Execute experiments E1..E8 (Section 12) and save results/*.mat.

cfg = config();
assert(isfile('tuned.mat'), 'tuned.mat not found. Run tune.m first.');
td = load('tuned.mat');

if ~isfolder('results')
    mkdir('results');
end

F_ctrl  = td.F_best;
Kg_ctrl = td.Kg_best;
ctrl_A  = struct('F', F_ctrl);
ctrl_B  = struct('Kg', Kg_ctrl);

fprintf('=== Running Experiments (M = %d, seed = %d) ===\n', ...
    cfg.sim.M, cfg.sim.seed_eval);
dW = make_noise(cfg.sim.seed_eval, cfg.sim.K, cfg.sim.M, cfg.sim.Ts);

k_skip = round(cfg.sim.t_skip / cfg.sim.Ts);
idx_range = (k_skip + 1):cfg.sim.K;
ex_idx = cfg.exp.ex_run;

%% E1: Nominal (Open, A, B)
fprintf('\n--- E1: Nominal ---\n');
out_open = simulate(cfg.P_true, cfg.P_nom, cfg.sim, dW, 'open');
out_A    = simulate(cfg.P_true, cfg.P_nom, cfg.sim, dW, 'pll', ctrl_A);
out_B    = simulate(cfg.P_true, cfg.P_nom, cfg.sim, dW, 'lqi', ctrl_B);

m_open = metrics(out_open, cfg);
m_A    = metrics(out_A, cfg);
m_B    = metrics(out_B, cfg);

% Paired difference D_B - D_A
dD_BA_runs = m_B.D_runs - m_A.D_runs;
dD_BA_mean = mean(dD_BA_runs);
dD_BA_ci   = cfg.sim.ci_z * std(dD_BA_runs) / sqrt(cfg.sim.M);

print_metrics('Open', m_open);
print_metrics('A (PLL)', m_A);
print_metrics('B (LQI)', m_B);
fprintf('  Paired (B - A) Delta D = %.4f +/- %.4f\n', dD_BA_mean, dD_BA_ci);

% Extract plotting summaries from E1 (keep saved .mat compact)
t_vec = (0:(cfg.sim.K - 1)) * cfg.sim.Ts;
r_ref = [zeros(1, cfg.sim.K); -sin(cfg.P_nom.Omega0 * t_vec); cos(cfg.P_nom.Omega0 * t_vec)];

e1_traj = struct();
e1_traj.t_vec    = t_vec;
e1_traj.z_ref    = r_ref(1 + 2, :);
e1_traj.z_open_ex = out_open.r_true(1 + 2, :, ex_idx);
e1_traj.z_A_ex    = out_A.r_true(1 + 2, :, ex_idx);
e1_traj.z_B_ex    = out_B.r_true(1 + 2, :, ex_idx);
e1_traj.u_A_ex    = out_A.u(:, ex_idx)';
e1_traj.u_B_ex    = out_B.u(:, ex_idx)';
e1_traj.a_A_ex    = out_A.a(:, ex_idx)';
e1_traj.a_B_ex    = out_B.a(:, ex_idx)';
e1_traj.r_hat_B_ex = out_B.r_hat(:, :, ex_idx);
e1_traj.r_B_ex     = out_B.r_true(:, :, ex_idx);
e1_traj.r_pred_B_ex = out_B.r_pred(:, :, ex_idx);

% Ensemble mean z(t) and D(t) with 95% CI
ci_fac = cfg.sim.ci_z / sqrt(cfg.sim.M);
e1_traj.z_mean_open = mean(reshape(out_open.r_true(1 + 2, :, :), cfg.sim.K, cfg.sim.M), 2)';
e1_traj.z_mean_A    = mean(reshape(out_A.r_true(1 + 2, :, :), cfg.sim.K, cfg.sim.M), 2)';
e1_traj.z_mean_B    = mean(reshape(out_B.r_true(1 + 2, :, :), cfg.sim.K, cfg.sim.M), 2)';

D_t_A = reshape(sum(out_A.r_true .* r_ref, 1), cfg.sim.K, cfg.sim.M);
D_t_B = reshape(sum(out_B.r_true .* r_ref, 1), cfg.sim.K, cfg.sim.M);
e1_traj.D_t_A_mean = mean(D_t_A, 2)';
e1_traj.D_t_A_ci   = ci_fac * std(D_t_A, 0, 2)';
e1_traj.D_t_B_mean = mean(D_t_B, 2)';
e1_traj.D_t_B_ci   = ci_fac * std(D_t_B, 0, 2)';

% Phase error histogram data (t_k >= t_skip) for A and B
e1_traj.e_A_samples = compute_wrapped_e(out_A.r_true, idx_range, t_vec, cfg.P_nom.Omega0);
e1_traj.e_B_samples = compute_wrapped_e(out_B.r_true, idx_range, t_vec, cfg.P_nom.Omega0);

clear out_open out_A out_B D_t_A D_t_B;

%% E2: Ablations (B without predictor, B without integrator)
fprintf('\n--- E2: Ablations ---\n');
out_B_nopred = simulate(cfg.P_true, cfg.P_nom, cfg.sim, dW, 'lqi', ctrl_B, struct('no_predictor', true));
m_B_nopred = metrics(out_B_nopred, cfg);
clear out_B_nopred;
print_metrics('B (no pred)', m_B_nopred);

[Kg_noint, ~] = design_lqi(cfg.P_nom, cfg.sim, td.rho_R_best, td.Ti_best, true);
out_B_noint = simulate(cfg.P_true, cfg.P_nom, cfg.sim, dW, 'lqi', struct('Kg', Kg_noint), struct('no_integrator', true));
m_B_noint = metrics(out_B_noint, cfg);
clear out_B_noint;
print_metrics('B (no int)', m_B_noint);

save('results/E1_E2.mat', 'm_open', 'm_A', 'm_B', 'dD_BA_mean', 'dD_BA_ci', ...
    'm_B_nopred', 'm_B_noint', 'e1_traj');

%% E3: Gain mismatch eps
fprintf('\n--- E3: Gain mismatch eps ---\n');
n_eps = length(cfg.exp.eps_list);
E3 = init_sweep(n_eps);
for i = 1:n_eps
    P_t = cfg.P_true;
    P_t.eps = cfg.exp.eps_list(i);
    [mA, mB] = run_pair(P_t, cfg.P_nom, cfg, dW, ctrl_A, ctrl_B);
    E3 = set_sweep(E3, i, mA, mB);
    fprintf('  eps=%+.2f: D_A=%.4f, D_B=%.4f\n', P_t.eps, E3.A(i).D_mean, E3.B(i).D_mean);
end

%% E4: Detuning dw/(2*pi)
fprintf('\n--- E4: Detuning dw ---\n');
n_dw = length(cfg.exp.dw_hz);
E4 = init_sweep(n_dw);
for i = 1:n_dw
    P_t = cfg.P_true;
    P_t.dw = 2 * pi * cfg.exp.dw_hz(i);
    [mA, mB] = run_pair(P_t, cfg.P_nom, cfg, dW, ctrl_A, ctrl_B);
    E4 = set_sweep(E4, i, mA, mB);
    fprintf('  dw/2pi=%+.2f MHz: D_A=%.4f, D_B=%.4f\n', cfg.exp.dw_hz(i)/1e6, E4.A(i).D_mean, E4.B(i).D_mean);
end

%% E5: True delay tau
fprintf('\n--- E5: True delay tau ---\n');
n_tau = length(cfg.exp.tau_list);
E5 = init_sweep(n_tau);
for i = 1:n_tau
    P_t = cfg.P_true;
    P_t.tau = cfg.exp.tau_list(i);
    [mA, mB] = run_pair(P_t, cfg.P_nom, cfg, dW, ctrl_A, ctrl_B);
    E5 = set_sweep(E5, i, mA, mB);
    fprintf('  tau=%.0f ns: D_A=%.4f, D_B=%.4f\n', P_t.tau*1e9, E5.A(i).D_mean, E5.B(i).D_mean);
end

%% E6: Matched efficiency eta
fprintf('\n--- E6: Matched eta ---\n');
n_eta = length(cfg.exp.eta_list);
E6 = init_sweep(n_eta);
for i = 1:n_eta
    P_t = cfg.P_true; P_t.eta = cfg.exp.eta_list(i);
    P_n = cfg.P_nom;  P_n.eta = cfg.exp.eta_list(i);
    [mA, mB] = run_pair(P_t, P_n, cfg, dW, ctrl_A, ctrl_B);
    E6 = set_sweep(E6, i, mA, mB);
    fprintf('  eta=%.2f: D_A=%.4f, D_B=%.4f\n', P_t.eta, E6.A(i).D_mean, E6.B(i).D_mean);
end

%% E7: True T1 (gu kept nominal)
fprintf('\n--- E7: True T1 ---\n');
n_T1 = length(cfg.exp.T1_list);
E7 = init_sweep(n_T1);
for i = 1:n_T1
    P_t = cfg.P_true;
    P_t.T1     = cfg.exp.T1_list(i);
    P_t.Gamma1 = 1 / P_t.T1;
    P_t.Gamma2 = P_t.Gamma1 / 2 + P_t.gu + P_t.Gphi;
    [mA, mB] = run_pair(P_t, cfg.P_nom, cfg, dW, ctrl_A, ctrl_B);
    E7 = set_sweep(E7, i, mA, mB);
    fprintf('  T1=%.0f us: D_A=%.4f, D_B=%.4f\n', P_t.T1*1e6, E7.A(i).D_mean, E7.B(i).D_mean);
end

save('results/E3_E7.mat', 'E3', 'E4', 'E5', 'E6', 'E7');

%% E8: 2-D map eps x dw
fprintf('\n--- E8: 2-D map (eps x dw) ---\n');
E8_A_D    = zeros(n_eps, n_dw);
E8_A_D_ci = zeros(n_eps, n_dw);
E8_B_D    = zeros(n_eps, n_dw);
E8_B_D_ci = zeros(n_eps, n_dw);

for i = 1:n_eps
    for j = 1:n_dw
        P_t = cfg.P_true;
        P_t.eps = cfg.exp.eps_list(i);
        P_t.dw  = 2 * pi * cfg.exp.dw_hz(j);
        [mA, mB] = run_pair(P_t, cfg.P_nom, cfg, dW, ctrl_A, ctrl_B);
        E8_A_D(i, j)    = mA.D_mean;
        E8_A_D_ci(i, j) = mA.D_ci;
        E8_B_D(i, j)    = mB.D_mean;
        E8_B_D_ci(i, j) = mB.D_ci;
        fprintf('  (eps=%+.2f, dw=%+.1fMHz): D_A=%.4f, D_B=%.4f\n', ...
            P_t.eps, cfg.exp.dw_hz(j)/1e6, mA.D_mean, mB.D_mean);
    end
end

save('results/E8.mat', 'E8_A_D', 'E8_A_D_ci', 'E8_B_D', 'E8_B_D_ci');
fprintf('\nAll experiments complete and saved to results/*.mat\n');
end

function [mA, mB] = run_pair(P_t, P_n, cfg, dW, ctrl_A, ctrl_B)
outA = simulate(P_t, P_n, cfg.sim, dW, 'pll', ctrl_A);
mA = strip_runs(metrics(outA, cfg, P_n));
clear outA;
outB = simulate(P_t, P_n, cfg.sim, dW, 'lqi', ctrl_B);
mB = strip_runs(metrics(outB, cfg, P_n));
clear outB;
end

function m_s = strip_runs(m)
m_s = struct();
fields = {'D_mean', 'D_ci', 'F_target_mean', 'F_target_ci', ...
          'e_rms_mean', 'e_rms_ci', 'r_yz_mean', 'r_yz_ci', 'Ju_mean', 'Ju_ci'};
for k = 1:length(fields)
    m_s.(fields{k}) = m.(fields{k});
end
if isfield(m, 'F_est_mean')
    m_s.F_est_mean  = m.F_est_mean;
    m_s.F_est_ci    = m.F_est_ci;
    m_s.F_pred_mean = m.F_pred_mean;
    m_s.F_pred_ci   = m.F_pred_ci;
end
end

function sw = init_sweep(n)
sw = struct('A', [], 'B', [], 'n', n);
end

function sw = set_sweep(sw, i, mA, mB)
if i == 1
    sw.A = repmat(mA, 1, sw.n);
    sw.B = repmat(mB, 1, sw.n);
else
    sw.A(i) = mA;
    sw.B(i) = mB;
end
end

function e_all = compute_wrapped_e(r_true, idx_range, t_vec, Omega0)
[~, ~, M] = size(r_true);
n_pts = length(idx_range);
y_sub = reshape(r_true(2, idx_range, :), n_pts, M);
z_sub = reshape(r_true(1 + 2, idx_range, :), n_pts, M);
theta = atan2(-y_sub, z_sub);
e_diff = theta - (Omega0 * t_vec(idx_range))';
e_all = atan2(sin(e_diff), cos(e_diff));
e_all = e_all(:)';
end

function print_metrics(label, m)
fprintf('  %-12s: D=%.4f+/-%.4f, F_tgt=%.4f+/-%.4f, e_rms=%.4f+/-%.4f, r_yz=%.4f+/-%.4f, Ju=%.3e+/-%.3e', ...
    label, m.D_mean, m.D_ci, m.F_target_mean, m.F_target_ci, ...
    m.e_rms_mean, m.e_rms_ci, m.r_yz_mean, m.r_yz_ci, m.Ju_mean, m.Ju_ci);
if isfield(m, 'F_est_mean')
    fprintf(', F_est=%.4f+/-%.4f, F_pred=%.4f+/-%.4f', ...
        m.F_est_mean, m.F_est_ci, m.F_pred_mean, m.F_pred_ci);
end
fprintf('\n');
end
