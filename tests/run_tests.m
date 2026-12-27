function results = run_tests(up_to)
% RUN_TESTS  Execute acceptance tests T1..T8 (or up to specified test number).
%   results = run_tests(up_to)

if nargin < 1
    up_to = Inf;
end

cfg = config();
results = struct();

%% T1: Noise-free rotation
if up_to >= 1
    p0 = cfg.P_nom;
    p0.Gamma1 = 0;
    p0.Gphi   = 0;
    p0.Genv   = 0;
    p0.gu     = 0;
    p0.Gamma2 = 0;
    p0.eta    = 0;

    K = cfg.sim.K;
    Ts = cfg.sim.Ts;
    r = cfg.sim.r0;
    max_err = 0;
    for k = 0:(K - 1)
        t = k * Ts;
        y_ref = -sin(p0.Omega0 * t);
        z_ref =  cos(p0.Omega0 * t);
        err = max(abs(r(2) - y_ref), abs(r(3) - z_ref));
        if err > max_err
            max_err = err;
        end
        r = step_cond(r, p0.Omega0, 0, 0, p0, Ts);
    end
    pass_T1 = max_err < cfg.tests.tol_T1;
    fprintf('[T1] Noise-free rotation: max_err = %.3e (tol %.3e) -> %s\n', ...
        max_err, cfg.tests.tol_T1, pass_str(pass_T1));
    results.T1 = pass_T1;
    assert(pass_T1, 'T1 failed!');
end

%% T2: Vectorized Bloch formulas vs 2x2 matrix formulas
if up_to >= 2
    p = cfg.P_nom;
    Ts = cfg.sim.Ts;
    n_test = cfg.tests.T2_n_rand;
    rng(cfg.tests.T2_seed);

    % Generate random valid Bloch vectors (||r|| <= 1)
    dirs = randn(1 + 2, n_test);
    dirs = dirs ./ vecnorm(dirs);
    radii = rand(1, n_test);
    r_mat = dirs .* radii;

    Omega_vec = p.Omega0 * (1 + (rand(1, n_test) - 1/2));
    dw_vec    = p.Omega0 * (rand(1, n_test) - 1/2);
    dy_vec    = sqrt(Ts) * randn(1, n_test);

    r_cond_vec = step_cond(r_mat, Omega_vec, dw_vec, dy_vec, p, Ts);
    r_det_vec  = step_det(r_mat, Omega_vec, dw_vec, p, Ts);

    I2 = eye(2);
    sx = [0 1; 1 0];
    sy = [0 -1i; 1i 0];
    sz = [1 0; 0 -1];
    sm = [0 1; 0 0];
    c  = sqrt(p.Gphi / 2) * sz;
    Lu = sqrt(p.gu / 2) * sz;
    L1 = sqrt(p.Gamma1) * sm;
    A  = c' * c + Lu' * Lu + L1' * L1;

    max_diff_cond = 0;
    max_diff_det  = 0;
    for j = 1:n_test
        rho = (I2 + r_mat(1,j)*sx + r_mat(2,j)*sy + r_mat(3,j)*sz) / 2;
        Om = Omega_vec(j);
        dw = dw_vec(j);
        dy = dy_vec(j);
        w = sqrt(Om^2 + dw^2);
        if w == 0
            U = I2;
        else
            U = cos(w*Ts/2)*I2 - 1i*sin(w*Ts/2)*(Om*sx + dw*sz)/w;
        end
        rr = U * rho * U';

        Mk = I2 - (1/2)*A*Ts + sqrt(p.eta)*c*dy + (p.eta/2)*(c*c)*(dy^2 - Ts);
        out_c = Mk*rr*Mk' + ((1 - p.eta)*c*rr*c' + Lu*rr*Lu' + L1*rr*L1')*Ts;
        rho_c = out_c / trace(out_c);
        rc_ref = real([trace(rho_c*sx); trace(rho_c*sy); trace(rho_c*sz)]);

        M0 = I2 - (1/2)*A*Ts;
        out_d = M0*rr*M0' + (c*rr*c' + Lu*rr*Lu' + L1*rr*L1')*Ts;
        rho_d = out_d / trace(out_d);
        rd_ref = real([trace(rho_d*sx); trace(rho_d*sy); trace(rho_d*sz)]);

        max_diff_cond = max(max_diff_cond, max(abs(r_cond_vec(:,j) - rc_ref)));
        max_diff_det  = max(max_diff_det,  max(abs(r_det_vec(:,j)  - rd_ref)));
    end
    max_diff = max(max_diff_cond, max_diff_det);
    pass_T2 = max_diff < cfg.tests.tol_T2;
    fprintf('[T2] Vectorized vs matrix: max_diff = %.3e (tol %.3e) -> %s\n', ...
        max_diff, cfg.tests.tol_T2, pass_str(pass_T2));
    results.T2 = pass_T2;
    assert(pass_T2, 'T2 failed!');
end

%% T3: Physicality over a closed-loop-like trajectory
if up_to >= 3
    p = cfg.P_nom;
    Ts = cfg.sim.Ts;
    K = cfg.sim.K;
    dW = make_noise(cfg.tests.T3_seed, K, 1, Ts);
    kM = sqrt(2 * p.eta * p.Gphi);
    r = cfg.sim.r0;
    sx = [0 1; 1 0];
    sy = [0 -1i; 1i 0];
    sz = [1 0; 0 -1];
    I2 = eye(2);

    max_tr_err = 0;
    max_herm_err = 0;
    min_eig = Inf;
    for k = 1:K
        dy = kM * r(3) * Ts + dW(k);
        r = step_cond(r, p.Omega0, p.dw, dy, p, Ts);
        rho = (I2 + r(1)*sx + r(2)*sy + r(3)*sz) / 2;
        max_tr_err = max(max_tr_err, abs(trace(rho) - 1));
        max_herm_err = max(max_herm_err, max(max(abs(rho - rho'))));
        min_eig = min(min_eig, min(real(eig(rho))));
    end
    pass_T3 = (max_tr_err < cfg.tests.tol_T3) && ...
              (max_herm_err < cfg.tests.tol_T3) && ...
              (min_eig > -cfg.tests.tol_T3);
    fprintf('[T3] Physicality: |tr-1|=%.3e, herm=%.3e, min_eig=%.3e -> %s\n', ...
        max_tr_err, max_herm_err, min_eig, pass_str(pass_T3));
    results.T3 = pass_T3;
    assert(pass_T3, 'T3 failed!');
end

%% T4: Ensemble mean Bloch vector vs exact affine ODE solution (expm)
if up_to >= 4
    p = cfg.P_nom;
    Ts = cfg.sim.Ts;
    M_t = cfg.tests.M_T4;
    K_t = round(cfg.tests.T_T4 / Ts);
    dW = make_noise(cfg.tests.T3_seed, K_t, M_t, Ts);
    kM = sqrt(2 * p.eta * p.Gphi);

    r = repmat(cfg.sim.r0, 1, M_t);
    % Exact affine ODE: dr/dt = A_bloch * r + b_bloch
    % Augmented system: d/dt [r; 1] = [A_bloch, b_bloch; 0 0 0 0] * [r; 1]
    A_bloch = [ -p.Gamma2,   -p.dw,      0; ...
                 p.dw,       -p.Gamma2, -p.Omega0; ...
                 0,           p.Omega0, -p.Gamma1 ];
    b_bloch = [0; 0; p.Gamma1];
    M_aug = [A_bloch, b_bloch; zeros(1, 1 + 2), 0];
    Phi = expm(M_aug * Ts);

    r_exact = cfg.sim.r0;
    max_ratio = 0;
    max_diff_val = 0;
    for k = 1:K_t
        dy = kM * r(3, :) * Ts + dW(k, :);
        r = step_cond(r, p.Omega0, p.dw, dy, p, Ts);
        aug_next = Phi * [r_exact; 1];
        r_exact = aug_next(1:(1 + 2));

        r_mean = mean(r, 2);
        r_std  = std(r, 0, 2);
        tol_vec = cfg.tests.T4_sigmas * r_std / sqrt(M_t) + cfg.tests.T4_offset;
        diff_vec = abs(r_mean - r_exact);
        max_diff_val = max(max_diff_val, max(diff_vec));
        max_ratio = max(max_ratio, max(diff_vec ./ tol_vec));
    end
    pass_T4 = max_ratio <= 1;
    fprintf('[T4] Ensemble vs expm: max_diff=%.4f, max(diff/tol)=%.4f -> %s\n', ...
        max_diff_val, max_ratio, pass_str(pass_T4));
    results.T4 = pass_T4;
    assert(pass_T4, 'T4 failed!');
end

%% T5: Estimator identity (nominal closed-loop B: r_hat_m == r_true_m)
if up_to >= (1 + 2 + 2)
    dW_T5 = make_noise(cfg.tests.T5_seed, cfg.sim.K, 1, cfg.sim.Ts);
    [Kg_T5, ~] = design_lqi(cfg.P_nom, cfg.sim, 1, cfg.sim.Ti);
    ctrl_T5 = struct('Kg', Kg_T5);
    out_T5 = simulate(cfg.P_true, cfg.P_nom, cfg.sim, dW_T5, 'lqi', ctrl_T5);
    N_nom = round(cfg.P_nom.tau / cfg.sim.Ts);
    idx_valid = 1:(cfg.sim.K - N_nom);
    max_est_err = max(max(abs(out_T5.r_hat(:, idx_valid, 1) - out_T5.r_true(:, idx_valid, 1))));
    pass_T5 = max_est_err < cfg.tests.tol_T5;
    fprintf('[T5] Estimator identity: max_err = %.3e (tol %.3e) -> %s\n', ...
        max_est_err, cfg.tests.tol_T5, pass_str(pass_T5));
    results.T5 = pass_T5;
    assert(pass_T5, 'T5 failed!');
end

%% T6: Sign check (A and B beat open loop by > 0.1)
if up_to >= (2 + 2 + 2)
    if isfile('tuned.mat')
        td = load('tuned.mat');
        F_T6 = td.F_best;
        Kg_T6 = td.Kg_best;
    else
        F_T6 = cfg.tune.F0;
        [Kg_T6, ~] = design_lqi(cfg.P_nom, cfg.sim, 1, cfg.sim.Ti);
    end
    dW_T6 = make_noise(cfg.sim.seed_tune, cfg.sim.K, cfg.sim.M_tune, cfg.sim.Ts);
    out_open = simulate(cfg.P_true, cfg.P_nom, cfg.sim, dW_T6, 'open');
    out_pll  = simulate(cfg.P_true, cfg.P_nom, cfg.sim, dW_T6, 'pll', struct('F', F_T6));
    out_lqi  = simulate(cfg.P_true, cfg.P_nom, cfg.sim, dW_T6, 'lqi', struct('Kg', Kg_T6));

    m_open = metrics(out_open, cfg);
    m_pll  = metrics(out_pll, cfg);
    m_lqi  = metrics(out_lqi, cfg);

    diff_A = m_pll.D_mean - m_open.D_mean;
    diff_B = m_lqi.D_mean - m_open.D_mean;
    pass_T6 = (diff_A > cfg.tests.T6_min_diff) && (diff_B > cfg.tests.T6_min_diff);
    fprintf('[T6] Sign check: D_open=%.4f, D_A=%.4f (+%.4f), D_B=%.4f (+%.4f) -> %s\n', ...
        m_open.D_mean, m_pll.D_mean, diff_A, m_lqi.D_mean, diff_B, pass_str(pass_T6));
    results.T6 = pass_T6;
    assert(pass_T6, 'T6 failed!');
end

%% T7: Time-step convergence (Ts vs Ts/2 with pairwise-summed noise)
if up_to >= (2 + 2 + 2 + 1)
    if isfile('tuned.mat')
        td = load('tuned.mat');
        F_T7 = td.F_best;
        rho_R_T7 = td.rho_R_best;
        Ti_T7 = td.Ti_best;
        Kg_T7 = td.Kg_best;
    else
        F_T7 = cfg.tune.F0;
        rho_R_T7 = 1;
        Ti_T7 = cfg.sim.Ti;
        [Kg_T7, ~] = design_lqi(cfg.P_nom, cfg.sim, rho_R_T7, Ti_T7);
    end

    M_T7 = cfg.tests.M_T7;
    Ts_fine = cfg.sim.Ts / 2;
    K_fine  = 2 * cfg.sim.K;
    dW_fine = make_noise(cfg.sim.seed_eval, K_fine, M_T7, Ts_fine);
    dW_coarse = dW_fine(1:2:end, :) + dW_fine(2:2:end, :);

    sim_fine = cfg.sim;
    sim_fine.Ts = Ts_fine;
    sim_fine.K  = K_fine;
    sim_fine.N  = round(cfg.P_nom.tau / Ts_fine);
    [Kg_fine, ~] = design_lqi(cfg.P_nom, sim_fine, rho_R_T7, Ti_T7);

    % Test both PLL and LQI
    out_A_c = simulate(cfg.P_true, cfg.P_nom, cfg.sim,  dW_coarse, 'pll', struct('F', F_T7));
    out_A_f = simulate(cfg.P_true, cfg.P_nom, sim_fine, dW_fine,   'pll', struct('F', F_T7));
    cfg_fine = cfg;
    cfg_fine.sim = sim_fine;
    m_A_c = metrics(out_A_c, cfg);
    m_A_f = metrics(out_A_f, cfg_fine);
    dD_A = abs(m_A_f.D_mean - m_A_c.D_mean);

    out_B_c = simulate(cfg.P_true, cfg.P_nom, cfg.sim,  dW_coarse, 'lqi', struct('Kg', Kg_T7));
    out_B_f = simulate(cfg.P_true, cfg.P_nom, sim_fine, dW_fine,   'lqi', struct('Kg', Kg_fine));
    m_B_c = metrics(out_B_c, cfg);
    m_B_f = metrics(out_B_f, cfg_fine);
    dD_B = abs(m_B_f.D_mean - m_B_c.D_mean);

    pass_T7 = (dD_A < cfg.tests.tol_T7) && (dD_B < cfg.tests.tol_T7);
    fprintf('[T7] Time-step Ts vs Ts/2: |dD_A|=%.5f, |dD_B|=%.5f (tol %.3f) -> %s\n', ...
        dD_A, dD_B, cfg.tests.tol_T7, pass_str(pass_T7));
    results.T7 = pass_T7;
    assert(pass_T7, 'T7 failed!');
end

%% T8: Reproducibility (same seed, for vs parfor)
if up_to >= (2 + 2 + 2 + 2)
    M_T8 = cfg.sim.M_tune;
    dW_1 = make_noise(cfg.sim.seed_eval, cfg.sim.K, M_T8, cfg.sim.Ts);
    dW_2 = zeros(cfg.sim.K, M_T8);
    Ts_8 = cfg.sim.Ts;
    K_8  = cfg.sim.K;
    seed_8 = cfg.sim.seed_eval;
    parfor r_idx = 1:M_T8
        s_pf = RandStream('Threefry', 'Seed', seed_8);
        s_pf.Substream = r_idx;
        dW_2(:, r_idx) = sqrt(Ts_8) * randn(s_pf, K_8, 1);
    end
    noise_diff = max(max(abs(dW_1 - dW_2)));
    [Kg_T8, ~] = design_lqi(cfg.P_nom, cfg.sim, 1, cfg.sim.Ti);
    out_1 = simulate(cfg.P_true, cfg.P_nom, cfg.sim, dW_1, 'lqi', struct('Kg', Kg_T8));
    out_2 = simulate(cfg.P_true, cfg.P_nom, cfg.sim, dW_2, 'lqi', struct('Kg', Kg_T8));
    sim_diff = max(abs(out_1.r_true(:) - out_2.r_true(:)));
    pass_T8 = (noise_diff == 0) && (sim_diff == 0);
    fprintf('[T8] Reproducibility (for vs parfor): noise_diff=%.1e, sim_diff=%.1e -> %s\n', ...
        noise_diff, sim_diff, pass_str(pass_T8));
    results.T8 = pass_T8;
    assert(pass_T8, 'T8 failed!');
end

end

function s = pass_str(tf)
if tf
    s = 'PASS';
else
    s = 'FAIL';
end
end
