function pass_T9 = run_T9()
% RUN_T9  Verify Simulink model qubit_loop.slx matches simulate.m (Section 13.7).
%   Tests modes: open, pll, lqi. Checks plant z and u/u_max within 1e-9.

cfg = config();
mdl = cfg.slx.model_name;
if ~isfile([mdl '.slx'])
    build_model();
end

if isfile('tuned.mat')
    td = load('tuned.mat');
    F_val = td.F_best;
    Kg_val = td.Kg_best;
else
    F_val = cfg.tune.F0;
    [Kg_val, ~] = design_lqi(cfg.P_nom, cfg.sim, 1, cfg.sim.Ti);
end

K = cfg.sim.K;
Ts = cfg.sim.Ts;
dW = make_noise(cfg.tests.T9_seed, K, 1, Ts);
t_vec = (0:(K - 1))' * Ts;

assignin('base', 'cfg', cfg);
assignin('base', 'P_true', cfg.P_true);
assignin('base', 'P_nom', cfg.P_nom);
assignin('base', 'Ts', Ts);
assignin('base', 'F_ctrl', F_val);
assignin('base', 'Kg_ctrl', Kg_val);
assignin('base', 'Kg3', Kg_val(1 + 2));
assignin('base', 'u_max', cfg.sim.u_max);
assignin('base', 'dW_in', [t_vec, dW]);

load_system(mdl);

modes = {'open', 'pll', 'lqi'};
mode_codes = [cfg.sim.mode_open, cfg.sim.mode_pll, cfg.sim.mode_lqi];

pass_T9 = true;
for idx = 1:length(modes)
    m_name = modes{idx};
    m_code = mode_codes(idx);

    % MATLAB reference
    ctrl = struct('F', F_val, 'Kg', Kg_val);
    out_mat = simulate(cfg.P_true, cfg.P_nom, cfg.sim, dW, m_name, ctrl);
    z_mat = out_mat.r_true(1 + 2, :, 1)';
    u_mat = out_mat.u(:, 1);

    % Simulink simulation
    assignin('base', 'sim_mode', m_code);
    simOut = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
    z_slx_val = simOut.z_slx;
    u_slx_val = simOut.u_slx;

    err_z = max(abs(z_slx_val(:) - z_mat(:)));
    err_u = max(abs(u_slx_val(:) - u_mat(:))) / cfg.sim.u_max;

    ok = (err_z < cfg.tests.tol_T9) && (err_u < cfg.tests.tol_T9);
    pass_T9 = pass_T9 && ok;
    fprintf('[T9-%s] max|dz|=%.3e, max|du/u_max|=%.3e (tol %.3e) -> %s\n', ...
        m_name, err_z, err_u, cfg.tests.tol_T9, ternary(ok, 'PASS', 'FAIL'));
end

close_system(mdl, 0);
assert(pass_T9, 'T9 failed!');
end

function s = ternary(cond, a, b)
if cond
    s = a;
else
    s = b;
end
end
