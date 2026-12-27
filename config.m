function cfg = config()
% CONFIG  Central configuration for Robust Quantum Optimal Feedback Control.
%   All constants and parameters live in this file.
%   Tags:
%     [PAPER]   from Vijay et al., Nature 490, 77 (2012), arXiv:1205.5591
%     [DERIVED] computed from other entries
%     [CHOICE]  design decision of this project, NOT a physical fact

%% Physical and nominal plant parameters
P_nom = struct();
P_nom.Omega0  = 2*pi*3e6;              % Rabi / reference frequency [rad/s] [PAPER]
P_nom.T1      = 20e-6;                 % Relaxation time [s] [PAPER]
P_nom.Gamma1  = 1 / P_nom.T1;          % Relaxation rate = 5.0e4 [1/s] [DERIVED]
P_nom.Gphi    = 2*pi*0.134e6;          % Measurement-induced dephasing [1/s] [PAPER]
P_nom.Genv    = 2*pi*0.020e6;          % 1/T2*, includes Gamma1/2 [1/s] [PAPER]
P_nom.gu      = P_nom.Genv - P_nom.Gamma1/2; % Unmonitored pure dephasing [1/s] [DERIVED]
P_nom.Gamma2  = P_nom.Gamma1/2 + P_nom.gu + P_nom.Gphi; % Total dephasing = 2*pi*0.154e6 [1/s] [DERIVED]
P_nom.eta     = 0.46;                  % Detector efficiency (eta_det) [PAPER]
P_nom.eta_tot = 0.40;                  % Overall efficiency, used ONLY for initial F [PAPER]
P_nom.tau     = 250e-9;                % Total loop delay [s] [PAPER]
P_nom.fc      = 10e6;                  % LPF cutoff [Hz] [PAPER]
P_nom.lpf_order = 1;                   % First-order LPF [CHOICE]
P_nom.eps     = 0;                     % Nominal gain error [CHOICE]
P_nom.dw      = 0;                     % Nominal detuning [rad/s] [CHOICE]

% Separate plant struct so mismatch can be applied to the plant only
P_true = P_nom;

%% Simulation and control parameters
sim = struct();
sim.Ts        = 5e-9;                  % Time step [s] [CHOICE]
sim.N         = round(P_nom.tau / sim.Ts); % Delay steps = 50 [DERIVED]
sim.T         = 80e-6;                 % Run length [s] [PAPER]
sim.K         = round(sim.T / sim.Ts); % Number of steps = 16000 [DERIVED]
sim.t_skip    = 10e-6;                 % Initial transient excluded from metrics [s] [CHOICE]
sim.M         = 500;                   % Monte Carlo evaluation runs [CHOICE]
sim.M_tune    = 100;                   % Monte Carlo tuning runs [CHOICE]
sim.seed_eval = 1001;                  % Evaluation RNG seed [CHOICE]
sim.seed_tune = 2002;                  % Tuning RNG seed [CHOICE]
sim.u_max     = 0.2 * P_nom.Omega0;    % Command limit [rad/s] [CHOICE]
sim.e_max     = 0.2;                   % LQI weight scale [rad] [CHOICE]
sim.Ti        = 1e-6;                  % Integrator weight time scale [s] [CHOICE]
sim.ci_z      = 1.96;                  % 95% CI z-score [CHOICE]

% Initial states (Bloch vector and density matrix for |0> = [1; 0])
sim.r0        = [0; 0; 1];             % Initial Bloch vector (ground state z=+1) [PAPER]
sim.rho0      = [1 0; 0 0];            % Initial density matrix |0><0| [PAPER]

% Mode codes (used in simulate.m and Simulink Multiport Switch)
sim.mode_open = 0;
sim.mode_pll  = 1;
sim.mode_lqi  = 2;

%% Tuning grids
tune = struct();
tune.F0       = sqrt(P_nom.eta_tot) * P_nom.Gamma2 / P_nom.Omega0; % Initial PLL gain [PAPER]
tune.F_mults  = [0.25 0.5 0.75 1 1.5 2 3 4]; % PLL gain multipliers [CHOICE]
tune.rho_R    = [0.1 0.3 1 3 10];      % LQI control weight grid [CHOICE]
tune.Ti       = [0.5 1 2 5] * 1e-6;    % LQI integrator time scale grid [CHOICE]

%% Acceptance test parameters and tolerances [CHOICE]
tests = struct();
tests.tol_T1      = 1e-9;              % T1 noise-free rotation error tolerance [CHOICE]
tests.tol_T2      = 1e-12;             % T2 vectorized vs matrix tolerance [CHOICE]
tests.tol_T3      = 1e-12;             % T3 physicality tolerance [CHOICE]
tests.M_T4        = 2000;              % T4 ensemble runs [CHOICE]
tests.T_T4        = 20e-6;             % T4 run length [s] [CHOICE]
tests.T4_sigmas   = 4;                 % T4 standard error multiplier [CHOICE]
tests.T4_offset   = 0.01;              % T4 additive tolerance [CHOICE]
tests.tol_T5      = 1e-10;             % T5 estimator identity tolerance [CHOICE]
tests.T6_min_diff = 0.1;               % T6 minimum D improvement over open loop [CHOICE]
tests.M_T7        = 200;               % T7 time-step convergence runs [CHOICE]
tests.tol_T7      = 0.01;              % T7 maximum |Delta D| [CHOICE]
tests.tol_T9      = 1e-9;              % T9 Simulink vs MATLAB tolerance [CHOICE]
tests.T2_n_rand   = 20;                % T2 number of random test states [CHOICE]
tests.T2_seed     = 42;                % T2 RNG seed [CHOICE]
tests.T3_seed     = 99;                % T3 RNG seed [CHOICE]
tests.T5_seed     = 77;                % T5 RNG seed [CHOICE]
tests.T9_seed     = 33;                % T9 RNG seed [CHOICE]
tests.T9_K        = 2000;              % T9 test steps (10 us, covers delay & closed loop) [CHOICE]
tests.D_max_ref   = sqrt(P_nom.eta_tot); % Sanity reference sqrt(eta_tot) = 0.6325 [PAPER]
tests.eig_limit   = 1;                 % Stability bound max(abs(eig)) < 1

%% Experiment sweep values [CHOICE]
exp = struct();
exp.eps_list  = [-0.10 -0.05 0 0.05 0.10];          % E3 gain mismatch [CHOICE]
exp.dw_hz     = [-0.2 -0.1 0 0.1 0.2] * 1e6;        % E4 detuning in Hz (dw/(2*pi)) [CHOICE]
exp.tau_list  = [200 225 250 275 300] * 1e-9;       % E5 true delay [s] [CHOICE]
exp.eta_list  = [0.2 0.46 0.7 1.0];                 % E6 matched efficiency [CHOICE]
exp.T1_list   = [15 20 25] * 1e-6;                  % E7 true T1 [s] [CHOICE]
exp.hist_bins = 60;                                 % Histogram bin count for Fig 4 [CHOICE]
exp.ex_run    = 1;                                  % Example trajectory run index [CHOICE]

%% Calibration parameters (calibrate_eps.m)
cal = struct();
cal.M         = 100;                   % Open-loop calibration shots [CHOICE]
cal.seed      = 3003;                  % Calibration RNG seed [CHOICE]
cal.eps_grid  = -0.12:0.02:0.12;       % Filter bank grid [CHOICE]
cal.tol_eps   = 0.005;                 % 0.5% accuracy tolerance (T10) [CHOICE]

%% Simulink model settings
slx = struct();
slx.model_name = 'qubit_loop';
slx.fig_dpi    = 200;
slx.t_end_full = (sim.K - 1) * sim.Ts;

%% Assemble output
cfg = struct();
cfg.P_nom  = P_nom;
cfg.P_true = P_true;
cfg.sim    = sim;
cfg.tune   = tune;
cfg.tests  = tests;
cfg.exp    = exp;
cfg.cal    = cal;
cfg.slx    = slx;
end
