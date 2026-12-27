function make_calibrated_figures()
% MAKE_CALIBRATED_FIGURES  Plot uncalibrated vs calibrated E3 and E8 results.

cfg = config();
assert(isfile('results/E3_E7.mat'),    'Missing results/E3_E7.mat');
assert(isfile('results/E8.mat'),       'Missing results/E8.mat');
assert(isfile('results/E3_E8_cal.mat'),'Missing results/E3_E8_cal.mat');

load('results/E3_E7.mat', 'E3');
load('results/E8.mat');
load('results/E3_E8_cal.mat');

if ~isfolder('figures')
    mkdir('figures');
end
dpi_flag = ['-r' num2str(cfg.slx.fig_dpi)];
eps_pct = cfg.exp.eps_list * 100;

%% Fig 10: E3 Uncalibrated vs Calibrated
f10 = figure('Visible', 'off', 'Color', 'w', 'Position', [100, 100, 820, 500]);
errorbar(eps_pct, [E3.A.D_mean],     [E3.A.D_ci],     'b--o', 'LineWidth', 1.2, 'MarkerSize', 6); hold on;
errorbar(eps_pct, [E3_cal.A.D_mean], [E3_cal.A.D_ci], 'b-o',  'LineWidth', 1.6, 'MarkerSize', 6);
errorbar(eps_pct, [E3.B.D_mean],     [E3.B.D_ci],     'r--s', 'LineWidth', 1.2, 'MarkerSize', 6);
errorbar(eps_pct, [E3_cal.B.D_mean], [E3_cal.B.D_ci], 'r-s',  'LineWidth', 1.6, 'MarkerSize', 6);
xlabel('True Gain Mismatch \epsilon (%)');
ylabel('Mean Synchronization Efficiency D');
title('E3: Gain Mismatch Robustness (Uncalibrated vs. Calibrated)');
legend('A (PLL) Uncalibrated', 'A (PLL) Calibrated', ...
       'B (LQI) Uncalibrated', 'B (LQI) Calibrated', 'Location', 'south');
grid on;
save_light_fig(f10, 'figures/fig10_E3_calibrated', dpi_flag);

%% Fig 11: E8 Heatmaps Uncalibrated vs Calibrated
f11 = figure('Visible', 'off', 'Color', 'w', 'Position', [100, 100, 1050, 780]);
c_min = min([E8_A_D(:); E8_B_D(:); E8_cal_A_D(:); E8_cal_B_D(:)]);
c_max = max([E8_A_D(:); E8_B_D(:); E8_cal_A_D(:); E8_cal_B_D(:)]);
dw_mhz = cfg.exp.dw_hz / 1e6;

subplot(2, 2, 1);
imagesc(dw_mhz, eps_pct, E8_A_D);
set(gca, 'YDir', 'normal'); clim([c_min, c_max]); colorbar;
xlabel('\Delta\omega / (2\pi) [MHz]'); ylabel('\epsilon (%)');
title('E8: A (PLL) Uncalibrated');

subplot(2, 2, 2);
imagesc(dw_mhz, eps_pct, E8_cal_A_D);
set(gca, 'YDir', 'normal'); clim([c_min, c_max]); colorbar;
xlabel('\Delta\omega / (2\pi) [MHz]'); ylabel('\epsilon (%)');
title('E8: A (PLL) Calibrated');

subplot(2, 2, 3);
imagesc(dw_mhz, eps_pct, E8_B_D);
set(gca, 'YDir', 'normal'); clim([c_min, c_max]); colorbar;
xlabel('\Delta\omega / (2\pi) [MHz]'); ylabel('\epsilon (%)');
title('E8: B (LQI) Uncalibrated');

subplot(2, 2, 4);
imagesc(dw_mhz, eps_pct, E8_cal_B_D);
set(gca, 'YDir', 'normal'); clim([c_min, c_max]); colorbar;
xlabel('\Delta\omega / (2\pi) [MHz]'); ylabel('\epsilon (%)');
title('E8: B (LQI) Calibrated');

save_light_fig(f11, 'figures/fig11_E8_calibrated', dpi_flag);

fprintf('Generated figures/fig10_E3_calibrated.{png,pdf} and figures/fig11_E8_calibrated.{png,pdf}\n');
end

function save_light_fig(fig_h, base_path, dpi_flag)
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
