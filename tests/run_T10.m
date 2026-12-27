function pass_T10 = run_T10()
% RUN_T10  Verify calibrate_eps recovers true eps within 0.5% (0.005).

cfg = config();
eps_true_list = cfg.exp.eps_list;
pass_T10 = true;

fprintf('=== T10: Calibration Accuracy (tol = %.4f) ===\n', cfg.cal.tol_eps);
for i = 1:length(eps_true_list)
    P_t = cfg.P_true;
    P_t.eps = eps_true_list(i);
    eps_hat = calibrate_eps(P_t, cfg);
    err = abs(eps_hat - P_t.eps);
    ok = err < cfg.cal.tol_eps;
    pass_T10 = pass_T10 && ok;
    fprintf('  eps_true=%+.4f -> eps_hat=%+.5f, |err|=%.5f -> %s\n', ...
        P_t.eps, eps_hat, err, ternary(ok, 'PASS', 'FAIL'));
end
assert(pass_T10, 'T10 failed!');
end

function s = ternary(cond, a, b)
if cond
    s = a;
else
    s = b;
end
end
