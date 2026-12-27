function make_figures()
% MAKE_FIGURES  Generate all figures (PNG and PDF) from saved results/*.mat only.

cfg = config();
assert(isfile('results/E1_E2.mat'), 'Missing results/E1_E2.mat');
assert(isfile('results/E3_E7.mat'), 'Missing results/E3_E7.mat');
assert(isfile('results/E8.mat'),    'Missing results/E8.mat');

load('results/E1_E2.mat');
load('results/E3_E7.mat');
load('results/E8.mat');

if ~isfolder('figures')
    mkdir('figures');
end

t_us = e1_traj.t_vec * 1e6;
dpi_flag = ['-r' num2str(cfg.slx.fig_dpi)];

%% Fig 1: Example trajectory z and reference (open / A / B)
% Show first 5 us and last 5 us for clarity of Rabi oscillations
f1 = figure('Visible', 'off', 'Color', 'w', 'Position', [100, 100, 1000, 650]);
t_win1 = t_us <= 5;
t_win2 = t_us >= (cfg.sim.T * 1e6 - 5);

subplot(2, 1, 1);
plot(t_us(t_win1), e1_traj.z_ref(t_win1), 'k--', 'LineWidth', 1.2); hold on;
plot(t_us(t_win1), e1_traj.z_open_ex(t_win1), 'Color', [0.6 0.6 0.6], 'LineWidth', 1.0);
plot(t_us(t_win1), e1_traj.z_A_ex(t_win1), 'b-', 'LineWidth', 1.1);
plot(t_us(t_win1), e1_traj.z_B_ex(t_win1), 'r-', 'LineWidth', 1.2);
xlabel('Time (\mus)'); ylabel('z(t)');
title('Example Trajectory z(t) vs Reference (0 - 5 \mus)');
legend('Reference', 'Open Loop', 'A (PLL)', 'B (LQI)', 'Location', 'best');
grid on;

subplot(2, 1, 2);
plot(t_us(t_win2), e1_traj.z_ref(t_win2), 'k--', 'LineWidth', 1.2); hold on;
plot(t_us(t_win2), e1_traj.z_open_ex(t_win2), 'Color', [0.6 0.6 0.6], 'LineWidth', 1.0);
plot(t_us(t_win2), e1_traj.z_A_ex(t_win2), 'b-', 'LineWidth', 1.1);
plot(t_us(t_win2), e1_traj.z_B_ex(t_win2), 'r-', 'LineWidth', 1.2);
xlabel('Time (\mus)'); ylabel('z(t)');
title('Example Trajectory z(t) vs Reference (75 - 80 \mus)');
grid on;
save_fig(f1, 'figures/fig1_example_trajectory', dpi_flag);

%% Fig 2: Ensemble mean z(t) (full envelope + zoomed steady-state window)
f2 = figure('Visible', 'off', 'Color', 'w', 'Position', [100, 100, 1000, 620]);
t_zoom = (t_us >= 10) & (t_us <= 13);
subplot(2, 1, 1);
plot(t_us, e1_traj.z_mean_open, 'Color', [0.5 0.5 0.5], 'LineWidth', 1.0); hold on;
plot(t_us, e1_traj.z_mean_A, 'b-', 'LineWidth', 1.0);
plot(t_us, e1_traj.z_mean_B, 'r-', 'LineWidth', 1.0);
xlabel('Time (\mus)'); ylabel('\langle z(t) \rangle');
title(sprintf('Ensemble Mean z(t) Full Run (M = %d)', cfg.sim.M));
legend('Open Loop', 'A (PLL)', 'B (LQI)', 'Location', 'northeast');
grid on;

subplot(2, 1, 2);
plot(t_us(t_zoom), e1_traj.z_mean_open(t_zoom), 'Color', [0.5 0.5 0.5], 'LineWidth', 1.1); hold on;
plot(t_us(t_zoom), e1_traj.z_mean_A(t_zoom), 'b-', 'LineWidth', 1.2);
plot(t_us(t_zoom), e1_traj.z_mean_B(t_zoom), 'r-', 'LineWidth', 1.2);
xlabel('Time (\mus)'); ylabel('\langle z(t) \rangle');
title('Ensemble Mean z(t) Zoomed (10 - 13 \mus)');
grid on;
save_fig(f2, 'figures/fig2_ensemble_mean_z', dpi_flag);

%% Fig 3: D(t) for A and B with 95% CI
f3 = figure('Visible', 'off', 'Color', 'w', 'Position', [100, 100, 950, 500]);
fill([t_us, fliplr(t_us)], ...
     [e1_traj.D_t_A_mean + e1_traj.D_t_A_ci, fliplr(e1_traj.D_t_A_mean - e1_traj.D_t_A_ci)], ...
     'b', 'FaceAlpha', 0.15, 'EdgeColor', 'none'); hold on;
fill([t_us, fliplr(t_us)], ...
     [e1_traj.D_t_B_mean + e1_traj.D_t_B_ci, fliplr(e1_traj.D_t_B_mean - e1_traj.D_t_B_ci)], ...
     'r', 'FaceAlpha', 0.15, 'EdgeColor', 'none');
pA = plot(t_us, e1_traj.D_t_A_mean, 'b-', 'LineWidth', 1.3);
pB = plot(t_us, e1_traj.D_t_B_mean, 'r-', 'LineWidth', 1.3);
yline(cfg.tests.D_max_ref, 'k--', 'LineWidth', 1.0);
xline(cfg.sim.t_skip * 1e6, 'k:', 'LineWidth', 1.0);
xlabel('Time (\mus)'); ylabel('D(t) = \langle r_{ref} \cdot r_{true} \rangle');
title('Synchronization Efficiency D(t) with 95% CI');
legend([pA, pB], {'A (PLL)', 'B (LQI)'}, 'Location', 'southeast');
grid on;
save_fig(f3, 'figures/fig3_D_of_t', dpi_flag);

%% Fig 4: Phase error e histogram (t_k >= t_skip)
f4 = figure('Visible', 'off', 'Color', 'w', 'Position', [100, 100, 850, 500]);
edges = linspace(-pi, pi, cfg.exp.hist_bins + 1);
histogram(e1_traj.e_A_samples, edges, 'Normalization', 'pdf', 'FaceColor', 'b', 'FaceAlpha', 0.4, 'EdgeColor', 'none'); hold on;
histogram(e1_traj.e_B_samples, edges, 'Normalization', 'pdf', 'FaceColor', 'r', 'FaceAlpha', 0.4, 'EdgeColor', 'none');
xlabel('Wrapped Phase Error e (rad)'); ylabel('Probability Density');
title('Phase Error Distribution (t_k \geq t_{skip})');
legend(sprintf('A (PLL), e_{rms}=%.3f rad', m_A.e_rms_mean), ...
       sprintf('B (LQI), e_{rms}=%.3f rad', m_B.e_rms_mean), 'Location', 'northwest');
xlim([-pi, pi]); grid on;
save_fig(f4, 'figures/fig4_e_histogram', dpi_flag);

%% Fig 5: Command u(t) (full run + zoomed steady-state window)
f5 = figure('Visible', 'off', 'Color', 'w', 'Position', [100, 100, 950, 620]);
u_max_mhz = cfg.sim.u_max / (2 * pi * 1e6);
t_zoom = (t_us >= 10) & (t_us <= 13);
subplot(2, 1, 1);
plot(t_us, e1_traj.u_A_ex / (2 * pi * 1e6), 'b-', 'LineWidth', 0.8); hold on;
plot(t_us, e1_traj.u_B_ex / (2 * pi * 1e6), 'r-', 'LineWidth', 0.8);
yline( u_max_mhz, 'k--', 'LineWidth', 1.0);
yline(-u_max_mhz, 'k--', 'LineWidth', 1.0);
xlabel('Time (\mus)'); ylabel('u / (2\pi) [MHz]');
title('Example Control Command u(t) Full Run');
legend('A (PLL)', 'B (LQI)', '\pm u_{max}', 'Location', 'northeast');
grid on;

subplot(2, 1, 2);
plot(t_us(t_zoom), e1_traj.u_A_ex(t_zoom) / (2 * pi * 1e6), 'b-', 'LineWidth', 1.1); hold on;
plot(t_us(t_zoom), e1_traj.u_B_ex(t_zoom) / (2 * pi * 1e6), 'r-', 'LineWidth', 1.1);
yline( u_max_mhz, 'k--', 'LineWidth', 1.0);
yline(-u_max_mhz, 'k--', 'LineWidth', 1.0);
xlabel('Time (\mus)'); ylabel('u / (2\pi) [MHz]');
title('Example Control Command u(t) Zoomed (10 - 13 \mus)');
grid on;
save_fig(f5, 'figures/fig5_command_u', dpi_flag);

%% Fig 6: F_est and F_pred (full run + zoomed steady-state window)
f6 = figure('Visible', 'off', 'Color', 'w', 'Position', [100, 100, 950, 620]);
N_nom = cfg.sim.N;
K = cfg.sim.K;
idx_est = 1:(K - N_nom);
F_est_ex  = single_bloch_fidelity(e1_traj.r_hat_B_ex(:, idx_est), e1_traj.r_B_ex(:, idx_est));
F_pred_ex = single_bloch_fidelity(e1_traj.r_pred_B_ex, e1_traj.r_B_ex);
t_est_us = t_us(idx_est);
z_est = (t_est_us >= 10) & (t_est_us <= 15);
z_prd = (t_us >= 10) & (t_us <= 15);

subplot(2, 1, 1);
plot(t_est_us, F_est_ex, 'b-', 'LineWidth', 1.0); hold on;
plot(t_us, F_pred_ex, 'r-', 'LineWidth', 1.0);
yline(m_B.F_est_mean,  'b--', 'LineWidth', 1.0);
yline(m_B.F_pred_mean, 'r--', 'LineWidth', 1.0);
xlabel('Time (\mus)'); ylabel('Uhlmann Fidelity');
title('Controller B: F_{est}(t) and F_{pred}(t) Full Run');
legend(sprintf('F_{est}(t) (ex), mean=%.4f', m_B.F_est_mean), ...
       sprintf('F_{pred}(t) (ex), mean=%.4f', m_B.F_pred_mean), 'Location', 'southeast');
ylim([0.85, 1.005]); grid on;

subplot(2, 1, 2);
plot(t_est_us(z_est), F_est_ex(z_est), 'b-', 'LineWidth', 1.2); hold on;
plot(t_us(z_prd), F_pred_ex(z_prd), 'r-', 'LineWidth', 1.2);
yline(m_B.F_est_mean,  'b--', 'LineWidth', 1.0);
yline(m_B.F_pred_mean, 'r--', 'LineWidth', 1.0);
xlabel('Time (\mus)'); ylabel('Uhlmann Fidelity');
title('Controller B: F_{est}(t) and F_{pred}(t) Zoomed (10 - 15 \mus)');
ylim([0.92, 1.002]); grid on;
save_fig(f6, 'figures/fig6_F_est_pred', dpi_flag);

%% Fig 7a..7e: One plot per robustness sweep (E3..E7)
plot_sweep(cfg.exp.eps_list * 100, E3, 'Gain Mismatch \epsilon (%)', 'E3: Gain Mismatch Robustness', 'figures/fig7a_E3_eps', dpi_flag);
plot_sweep(cfg.exp.dw_hz / 1e6,    E4, 'Detuning \Delta\omega / (2\pi) [MHz]', 'E4: Detuning Robustness', 'figures/fig7b_E4_dw', dpi_flag);
plot_sweep(cfg.exp.tau_list * 1e9, E5, 'True Loop Delay \tau [ns]', 'E5: Loop Delay Robustness', 'figures/fig7c_E5_tau', dpi_flag);
plot_sweep(cfg.exp.eta_list,       E6, 'Measurement Efficiency \eta', 'E6: Efficiency Sweep (Matched)', 'figures/fig7d_E6_eta', dpi_flag);
plot_sweep(cfg.exp.T1_list * 1e6,  E7, 'True T_1 [\mus]', 'E7: Relaxation Time T_1 Robustness', 'figures/fig7e_E7_T1', dpi_flag);

%% Fig 8: E8 2-D heatmaps (A and B)
f8 = figure('Visible', 'off', 'Color', 'w', 'Position', [100, 100, 1050, 450]);
c_min = min([E8_A_D(:); E8_B_D(:)]);
c_max = max([E8_A_D(:); E8_B_D(:)]);

subplot(1, 2, 1);
imagesc(cfg.exp.dw_hz / 1e6, cfg.exp.eps_list * 100, E8_A_D);
set(gca, 'YDir', 'normal'); clim([c_min, c_max]); colorbar;
xlabel('\Delta\omega / (2\pi) [MHz]'); ylabel('\epsilon (%)');
title('E8: Controller A (PLL) Mean D');

subplot(1, 2, 2);
imagesc(cfg.exp.dw_hz / 1e6, cfg.exp.eps_list * 100, E8_B_D);
set(gca, 'YDir', 'normal'); clim([c_min, c_max]); colorbar;
xlabel('\Delta\omega / (2\pi) [MHz]'); ylabel('\epsilon (%)');
title('E8: Controller B (LQI) Mean D');
save_fig(f8, 'figures/fig8_E8_heatmaps', dpi_flag);

%% Fig 9: Summary metrics table for E1 and E2
f9 = figure('Visible', 'off', 'Color', 'w', 'Position', [100, 100, 1250, 340]);
ax9 = axes('Parent', f9, 'Position', [0.02, 0.05, 0.96, 0.85], 'Visible', 'off');
xlim(ax9, [0, 1]); ylim(ax9, [0, 1]);
col_names = {'Controller', 'D', 'F_target', 'e_rms (rad)', 'r_yz', 'Ju (rad^2/s)', 'F_est', 'F_pred'};
rows = {
    'Open Loop',       fmt(m_open.D_mean, m_open.D_ci), fmt(m_open.F_target_mean, m_open.F_target_ci), fmt(m_open.e_rms_mean, m_open.e_rms_ci), fmt(m_open.r_yz_mean, m_open.r_yz_ci), sprintf('%.2e+/-%.2e', m_open.Ju_mean, m_open.Ju_ci), 'N/A', 'N/A';
    'A: PLL',          fmt(m_A.D_mean, m_A.D_ci),       fmt(m_A.F_target_mean, m_A.F_target_ci),       fmt(m_A.e_rms_mean, m_A.e_rms_ci),       fmt(m_A.r_yz_mean, m_A.r_yz_ci),       sprintf('%.2e+/-%.2e', m_A.Ju_mean, m_A.Ju_ci),       'N/A', 'N/A';
    'B: LQI (Full)',   fmt(m_B.D_mean, m_B.D_ci),       fmt(m_B.F_target_mean, m_B.F_target_ci),       fmt(m_B.e_rms_mean, m_B.e_rms_ci),       fmt(m_B.r_yz_mean, m_B.r_yz_ci),       sprintf('%.2e+/-%.2e', m_B.Ju_mean, m_B.Ju_ci),       fmt(m_B.F_est_mean, m_B.F_est_ci), fmt(m_B.F_pred_mean, m_B.F_pred_ci);
    'B: No Predictor', fmt(m_B_nopred.D_mean, m_B_nopred.D_ci), fmt(m_B_nopred.F_target_mean, m_B_nopred.F_target_ci), fmt(m_B_nopred.e_rms_mean, m_B_nopred.e_rms_ci), fmt(m_B_nopred.r_yz_mean, m_B_nopred.r_yz_ci), sprintf('%.2e+/-%.2e', m_B_nopred.Ju_mean, m_B_nopred.Ju_ci), fmt(m_B_nopred.F_est_mean, m_B_nopred.F_est_ci), fmt(m_B_nopred.F_pred_mean, m_B_nopred.F_pred_ci);
    'B: No Integrator',fmt(m_B_noint.D_mean, m_B_noint.D_ci), fmt(m_B_noint.F_target_mean, m_B_noint.F_target_ci), fmt(m_B_noint.e_rms_mean, m_B_noint.e_rms_ci), fmt(m_B_noint.r_yz_mean, m_B_noint.r_yz_ci), sprintf('%.2e+/-%.2e', m_B_noint.Ju_mean, m_B_noint.Ju_ci), fmt(m_B_noint.F_est_mean, m_B_noint.F_est_ci), fmt(m_B_noint.F_pred_mean, m_B_noint.F_pred_ci)
};
x_cols = [0.01, 0.14, 0.27, 0.40, 0.53, 0.65, 0.78, 0.90];
text(ax9, 0.5, 0.95, sprintf('E1 & E2 Summary (M = %d, 95%% CI) | Paired (B - A) \\DeltaD = %.4f \\pm %.4f', cfg.sim.M, dD_BA_mean, dD_BA_ci), ...
    'FontWeight', 'bold', 'FontSize', 11, 'HorizontalAlignment', 'center');
for c = 1:length(col_names)
    text(ax9, x_cols(c), 0.80, col_names{c}, 'FontWeight', 'bold', 'FontSize', 9, 'Interpreter', 'none');
end
line(ax9, [0.01, 0.99], [0.73, 0.73], 'Color', 'k', 'LineWidth', 1.0);
for r_i = 1:size(rows, 1)
    y_r = 0.73 - r_i * 0.12;
    for c = 1:length(col_names)
        text(ax9, x_cols(c), y_r, rows{r_i, c}, 'FontSize', 8.5, 'Interpreter', 'none');
    end
end
save_fig(f9, 'figures/fig9_E1_E2_table', dpi_flag);

fprintf('Generated all figures in figures/\n');
end

function F = single_bloch_fidelity(ra, rb)
dot_ab = sum(ra .* rb, 1);
na2 = sum(ra.^2, 1);
nb2 = sum(rb.^2, 1);
F = (1 + dot_ab + sqrt(max(0, 1 - na2) .* max(0, 1 - nb2))) / 2;
end

function plot_sweep(x_vals, sw, xlab, ttl, out_base, dpi_flag)
f = figure('Visible', 'off', 'Color', 'w', 'Position', [100, 100, 750, 480]);
DA = [sw.A.D_mean]; dA_ci = [sw.A.D_ci];
DB = [sw.B.D_mean]; dB_ci = [sw.B.D_ci];
errorbar(x_vals, DA, dA_ci, 'b-o', 'LineWidth', 1.4, 'MarkerSize', 6); hold on;
errorbar(x_vals, DB, dB_ci, 'r-s', 'LineWidth', 1.4, 'MarkerSize', 6);
xlabel(xlab); ylabel('Mean Synchronization Efficiency D');
title(ttl);
legend('A (PLL)', 'B (LQI)', 'Location', 'best');
grid on;
save_fig(f, out_base, dpi_flag);
end

function s = fmt(val, ci)
s = sprintf('%.4f +/- %.4f', val, ci);
end

function save_fig(fig_h, base_path, dpi_flag)
set(fig_h, 'Color', 'w', 'InvertHardcopy', 'off');
axs = findall(fig_h, 'Type', 'axes');
for idx = 1:length(axs)
    ax = axs(idx);
    set(ax, 'Color', 'w', 'XColor', 'k', 'YColor', 'k', 'ZColor', 'k', ...
        'GridColor', [0.8, 0.8, 0.8], 'GridAlpha', 1);
    set(ax.Title,  'Color', 'k');
    set(ax.XLabel, 'Color', 'k');
    set(ax.YLabel, 'Color', 'k');
end
txts = findall(fig_h, 'Type', 'text');
set(txts, 'Color', 'k');
lgs = findall(fig_h, 'Type', 'legend');
for idx = 1:length(lgs)
    set(lgs(idx), 'Color', 'w', 'TextColor', 'k', 'EdgeColor', 'k');
end
cbs = findall(fig_h, 'Type', 'colorbar');
for idx = 1:length(cbs)
    set(cbs(idx), 'Color', 'k');
end
print(fig_h, '-dpng', dpi_flag, [base_path '.png']);
print(fig_h, '-dpdf', '-bestfit', [base_path '.pdf']);
close(fig_h);
end
