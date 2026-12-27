function tuned = tune()
% TUNE  Grid-search tuning for Controller A (PLL) and Controller B (LQI).
%   Saves frozen gains to tuned.mat using seed_tune and M_tune.

cfg = config();
fprintf('=== Tuning Controllers (M_tune = %d, seed = %d) ===\n', ...
    cfg.sim.M_tune, cfg.sim.seed_tune);

dW_tune = make_noise(cfg.sim.seed_tune, cfg.sim.K, cfg.sim.M_tune, cfg.sim.Ts);

%% Tune Controller A (PLL)
F_grid = cfg.tune.F0 * cfg.tune.F_mults;
n_F = length(F_grid);
D_pll_grid    = zeros(1, n_F);
D_pll_ci_grid = zeros(1, n_F);

fprintf('\n--- Controller A (PLL) Tuning ---\n');
for i = 1:n_F
    F_val = F_grid(i);
    out = simulate(cfg.P_true, cfg.P_nom, cfg.sim, dW_tune, 'pll', struct('F', F_val));
    m = metrics(out, cfg);
    D_pll_grid(i)    = m.D_mean;
    D_pll_ci_grid(i) = m.D_ci;
    fprintf('  mult=%.2f (F=%.5f): D = %.4f +/- %.4f\n', ...
        cfg.tune.F_mults(i), F_val, m.D_mean, m.D_ci);
end

[D_pll_best, idx_F] = max(D_pll_grid);
F_best = F_grid(idx_F);
F_mult_best = cfg.tune.F_mults(idx_F);
fprintf('Best PLL: mult=%.2f, F_best=%.6f, D=%.4f +/- %.4f\n', ...
    F_mult_best, F_best, D_pll_best, D_pll_ci_grid(idx_F));

%% Tune Controller B (LQI)
rho_R_list = cfg.tune.rho_R;
Ti_list    = cfg.tune.Ti;
n_R  = length(rho_R_list);
n_Ti = length(Ti_list);

D_lqi_grid    = zeros(n_R, n_Ti);
D_lqi_ci_grid = zeros(n_R, n_Ti);
eig_grid      = zeros(n_R, n_Ti);

fprintf('\n--- Controller B (LQI) Tuning ---\n');
best_D_lqi = -Inf;
rho_R_best = rho_R_list(1);
Ti_best    = Ti_list(1);
Kg_best    = zeros(1, 1 + 2);
max_eig_best = 0;

for i = 1:n_R
    for j = 1:n_Ti
        rho_R_val = rho_R_list(i);
        Ti_val    = Ti_list(j);
        [Kg, max_eig] = design_lqi(cfg.P_nom, cfg.sim, rho_R_val, Ti_val);
        eig_grid(i, j) = max_eig;
        assert(max_eig < cfg.tests.eig_limit, 'Unstable LQI design!');

        out = simulate(cfg.P_true, cfg.P_nom, cfg.sim, dW_tune, 'lqi', struct('Kg', Kg));
        m = metrics(out, cfg);
        D_lqi_grid(i, j)    = m.D_mean;
        D_lqi_ci_grid(i, j) = m.D_ci;

        fprintf('  rho_R=%5.2f, Ti=%.1fus: D = %.4f +/- %.4f, max|eig|=%.5f\n', ...
            rho_R_val, Ti_val * 1e6, m.D_mean, m.D_ci, max_eig);

        if m.D_mean > best_D_lqi
            best_D_lqi   = m.D_mean;
            rho_R_best   = rho_R_val;
            Ti_best      = Ti_val;
            Kg_best      = Kg;
            max_eig_best = max_eig;
        end
    end
end

fprintf('\nBest LQI: rho_R=%.2f, Ti=%.1fus, D=%.4f\n', ...
    rho_R_best, Ti_best * 1e6, best_D_lqi);
fprintf('Kg_best = [%.6e, %.6e, %.6e]\n', Kg_best(1), Kg_best(2), Kg_best(1 + 2));
fprintf('max(abs(eig(Ad - Bd*Kg))) = %.6f (< 1)\n', max_eig_best);

tuned = struct();
tuned.F_best        = F_best;
tuned.F_mult_best   = F_mult_best;
tuned.F_grid        = F_grid;
tuned.D_pll_grid    = D_pll_grid;
tuned.D_pll_ci_grid = D_pll_ci_grid;
tuned.rho_R_best    = rho_R_best;
tuned.Ti_best       = Ti_best;
tuned.Kg_best       = Kg_best;
tuned.max_eig_best  = max_eig_best;
tuned.D_lqi_grid    = D_lqi_grid;
tuned.D_lqi_ci_grid = D_lqi_ci_grid;
tuned.eig_grid      = eig_grid;

save('tuned.mat', '-struct', 'tuned');
fprintf('Saved tuned.mat\n');
end
