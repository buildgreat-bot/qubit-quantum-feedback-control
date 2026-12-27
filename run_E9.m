function E9 = run_E9()
% RUN_E9  Compare LQI, P-only, and bang-bang (-u_max*sign(e)) using the
%   identical quantum filter, delay predictor, noise, and seed (M=500).
%   Saves results/E9.mat without overwriting existing results/*.mat.

cfg = config();
assert(isfile('tuned.mat'), 'tuned.mat not found.');
td = load('tuned.mat');

if ~isfolder('results')
    mkdir('results');
end

dW = make_noise(cfg.sim.seed_eval, cfg.sim.K, cfg.sim.M, cfg.sim.Ts);
k_skip = round(cfg.sim.t_skip / cfg.sim.Ts);
idx_range = (k_skip + 1):cfg.sim.K;
ci_fac = cfg.sim.ci_z / sqrt(cfg.sim.M);

fprintf('=== E9: LQI vs P-only vs Bang-Bang (M = %d, seed = %d) ===\n', ...
    cfg.sim.M, cfg.sim.seed_eval);

% 1. Full LQI
out_lqi = simulate(cfg.P_true, cfg.P_nom, cfg.sim, dW, 'lqi', struct('Kg', td.Kg_best));
E9.lqi = summarize_e9(out_lqi, cfg, idx_range, ci_fac);
clear out_lqi;

% 2. P-only (same Kg(1) on e, zero on ap and q)
Kg_p = [td.Kg_best(1), 0, 0];
out_p = simulate(cfg.P_true, cfg.P_nom, cfg.sim, dW, 'lqi', struct('Kg', Kg_p), struct('no_integrator', true));
E9.p_only = summarize_e9(out_p, cfg, idx_range, ci_fac);
clear out_p;

% 3. Bang-bang: -u_max * sign(e)
out_bang = simulate(cfg.P_true, cfg.P_nom, cfg.sim, dW, 'lqi', struct('Kg', td.Kg_best), struct('no_integrator', true, 'bang', true));
E9.bang = summarize_e9(out_bang, cfg, idx_range, ci_fac);
clear out_bang;

print_e9('LQI',       E9.lqi);
print_e9('P only',    E9.p_only);
print_e9('Bang-bang', E9.bang);

save('results/E9.mat', 'E9');
fprintf('Saved results/E9.mat\n');
end

function s = summarize_e9(out, cfg, idx_range, ci_fac)
m = metrics(out, cfg);
sat_runs = mean(abs(out.u(idx_range, :)) >= cfg.sim.u_max * (1 - 1e-9), 1);
s = struct();
s.D_mean   = m.D_mean;
s.D_ci     = m.D_ci;
s.Ju_mean  = m.Ju_mean;
s.Ju_ci    = m.Ju_ci;
s.sat_mean = mean(sat_runs);
s.sat_ci   = ci_fac * std(sat_runs);
end

function print_e9(name, s)
fprintf('  %-10s: D = %.4f +/- %.4f | Ju = %.3e +/- %.3e | sat = %.2f%% +/- %.2f%%\n', ...
    name, s.D_mean, s.D_ci, s.Ju_mean, s.Ju_ci, 100*s.sat_mean, 100*s.sat_ci);
end
