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
print(f10, '-dpng', dpi_flag, 'figures/fig10_E3_calibrated.png');
print(f10, '-dpdf', '-bestfit', 'figures/fig10_E3_calibrated.pdf');
close(f10);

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

print(f11, '-dpng', dpi_flag, 'figures/fig11_E8_calibrated.png');
print(f11, '-dpdf', '-bestfit', 'figures/fig11_E8_calibrated.pdf');
close(f11);

fprintf('Generated figures/fig10_E3_calibrated.{png,pdf} and figures/fig11_E8_calibrated.{png,pdf}\n');
end
