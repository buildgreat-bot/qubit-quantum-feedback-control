function run_calibrated_experiments()
% RUN_CALIBRATED_EXPERIMENTS  Rerun E3 and E8 with calibrate_eps compensation.
%   Saves results/E3_E8_cal.mat without overwriting existing results/*.mat.

cfg = config();
assert(isfile('tuned.mat'), 'tuned.mat not found.');
td = load('tuned.mat');

if ~isfolder('results')
    mkdir('results');
end

ctrl_A = struct('F', td.F_best);
ctrl_B = struct('Kg', td.Kg_best);

dW = make_noise(cfg.sim.seed_eval, cfg.sim.K, cfg.sim.M, cfg.sim.Ts);

eps_list = cfg.exp.eps_list;
dw_hz    = cfg.exp.dw_hz;
n_eps = length(eps_list);
n_dw  = length(dw_hz);

%% Calibrated E3 (dw = 0)
fprintf('=== Calibrated E3 (M = %d, seed = %d) ===\n', cfg.sim.M, cfg.sim.seed_eval);
E3_cal = struct('eps_hat', zeros(1, n_eps), 'eps_eff', zeros(1, n_eps));
for i = 1:n_eps
    P_t = cfg.P_true;
    P_t.eps = eps_list(i);
    eps_hat = calibrate_eps(P_t, cfg);
    P_cal = P_t;
    P_cal.eps = (1 + P_t.eps) / (1 + eps_hat) - 1;

    outA = simulate(P_cal, cfg.P_nom, cfg.sim, dW, 'pll', ctrl_A);
    mA = strip_runs(metrics(outA, cfg));
    clear outA;

    outB = simulate(P_cal, cfg.P_nom, cfg.sim, dW, 'lqi', ctrl_B);
    mB = strip_runs(metrics(outB, cfg));
    clear outB;

    E3_cal.eps_hat(i) = eps_hat;
    E3_cal.eps_eff(i) = P_cal.eps;
    if i == 1
        E3_cal.A = repmat(mA, 1, n_eps);
        E3_cal.B = repmat(mB, 1, n_eps);
    else
        E3_cal.A(i) = mA;
        E3_cal.B(i) = mB;
    end
    fprintf('  eps=%+.2f -> eps_hat=%+.5f, eps_eff=%+.5f | D_A=%.4f, D_B=%.4f\n', ...
        P_t.eps, eps_hat, P_cal.eps, mA.D_mean, mB.D_mean);
end

%% Calibrated E8 (eps x dw)
fprintf('\n=== Calibrated E8 (eps x dw) ===\n');
E8_cal_A_D    = zeros(n_eps, n_dw);
E8_cal_A_D_ci = zeros(n_eps, n_dw);
E8_cal_B_D    = zeros(n_eps, n_dw);
E8_cal_B_D_ci = zeros(n_eps, n_dw);
E8_eps_hat    = zeros(n_eps, n_dw);

for i = 1:n_eps
    for j = 1:n_dw
        P_t = cfg.P_true;
        P_t.eps = eps_list(i);
        P_t.dw  = 2 * pi * dw_hz(j);
        eps_hat = calibrate_eps(P_t, cfg);
        P_cal = P_t;
        P_cal.eps = (1 + P_t.eps) / (1 + eps_hat) - 1;

        outA = simulate(P_cal, cfg.P_nom, cfg.sim, dW, 'pll', ctrl_A);
        mA = strip_runs(metrics(outA, cfg));
        clear outA;

        outB = simulate(P_cal, cfg.P_nom, cfg.sim, dW, 'lqi', ctrl_B);
        mB = strip_runs(metrics(outB, cfg));
        clear outB;

        E8_eps_hat(i, j)    = eps_hat;
        E8_cal_A_D(i, j)    = mA.D_mean;
        E8_cal_A_D_ci(i, j) = mA.D_ci;
        E8_cal_B_D(i, j)    = mB.D_mean;
        E8_cal_B_D_ci(i, j) = mB.D_ci;
        fprintf('  (eps=%+.2f, dw=%+.1fMHz) eps_hat=%+.5f: D_A=%.4f, D_B=%.4f\n', ...
            P_t.eps, dw_hz(j)/1e6, eps_hat, mA.D_mean, mB.D_mean);
    end
end

save('results/E3_E8_cal.mat', 'E3_cal', ...
    'E8_cal_A_D', 'E8_cal_A_D_ci', 'E8_cal_B_D', 'E8_cal_B_D_ci', 'E8_eps_hat');
fprintf('Saved results/E3_E8_cal.mat\n');
end

function m_s = strip_runs(m)
m_s = struct();
fields = {'D_mean', 'D_ci', 'F_target_mean', 'F_target_ci', ...
          'e_rms_mean', 'e_rms_ci', 'r_yz_mean', 'r_yz_ci', ...
          'Ju_mean', 'Ju_ci', 'F_est_mean', 'F_est_ci', 'F_pred_mean', 'F_pred_ci'};
for k = 1:length(fields)
    if isfield(m, fields{k})
        m_s.(fields{k}) = m.(fields{k});
    end
end
end
