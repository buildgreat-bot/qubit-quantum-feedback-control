function build_model()
% BUILD_MODEL  Programmatically construct qubit_loop.slx (Section 13).
%   Creates visible blocks and wiring with named signal lines, fixed-step
%   discrete solver, no algebraic loops, and no persistent variables.

cfg = config();
mdl = cfg.slx.model_name;

if bdIsLoaded(mdl)
    close_system(mdl, 0);
end
if isfile([mdl '.slx'])
    delete([mdl '.slx']);
end

new_system(mdl);
load_system(mdl);

%% Solver and diagnostic configuration (Sections 13.3 & 13.6)
set_param(mdl, ...
    'SolverType', 'Fixed-step', ...
    'Solver', 'FixedStepDiscrete', ...
    'FixedStep', 'cfg.sim.Ts', ...
    'StartTime', '0', ...
    'StopTime', 'cfg.slx.t_end_full', ...
    'AlgebraicLoopMsg', 'error', ...
    'SaveTime', 'on', ...
    'TimeSaveName', 'tout', ...
    'SaveOutput', 'off');

% Store default workspace variables needed for model compilation
assignin('base', 'cfg', cfg);
assignin('base', 'P_true', cfg.P_true);
assignin('base', 'P_nom', cfg.P_nom);
assignin('base', 'sim_mode', cfg.sim.mode_lqi);
assignin('base', 'F_ctrl', cfg.tune.F0);
assignin('base', 'Kg_ctrl', zeros(1, 1 + 2));
if isfile('tuned.mat')
    td = load('tuned.mat');
    assignin('base', 'F_ctrl', td.F_best);
    assignin('base', 'Kg_ctrl', td.Kg_best);
end
if ~evalin('base', 'exist(''dW_in'', ''var'')')
    dW_def = make_noise(cfg.tests.T9_seed, cfg.sim.K, 1, cfg.sim.Ts);
    t_def = (0:(cfg.sim.K - 1))' * cfg.sim.Ts;
    assignin('base', 'dW_in', [t_def, dW_def]);
end

Ts_str = 'cfg.sim.Ts';

%% Top-level Counter k (0, 1, 2, ...) and dW_in From Workspace
add_block('simulink/Sources/From Workspace', [mdl '/dW_Source'], ...
    'VariableName', 'dW_in', ...
    'SampleTime', Ts_str, ...
    'Interpolate', 'off', ...
    'OutputAfterFinalValue', 'Setting to zero', ...
    'Position', [40, 260, 130, 290]);

add_block('simulink/Discrete/Unit Delay', [mdl '/k_Delay'], ...
    'InitialCondition', '0', ...
    'SampleTime', Ts_str, ...
    'Position', [80, 70, 115, 100]);

add_block('simulink/Sources/Constant', [mdl '/One_Const'], ...
    'Value', '1', ...
    'SampleTime', Ts_str, ...
    'Position', [20, 30, 50, 50]);

add_block('simulink/Math Operations/Sum', [mdl '/k_Inc'], ...
    'Inputs', '++', ...
    'Position', [150, 45, 175, 75]);

add_line(mdl, 'One_Const/1', 'k_Inc/1');
h = add_line(mdl, 'k_Delay/1', 'k_Inc/2'); set_param(h, 'Name', 'k');
add_line(mdl, 'k_Inc/1', 'k_Delay/1');

%% 1. Reference Subsystem: k -> theta_ref = Omega0 * k * Ts
sub_ref = [mdl '/Reference'];
add_block('simulink/Ports & Subsystems/Subsystem', sub_ref, 'Position', [230, 60, 330, 110]);
clear_subsystem(sub_ref);
add_block('simulink/Sources/In1', [sub_ref '/k'], 'Position', [30, 50, 60, 70]);
add_block('simulink/Math Operations/Gain', [sub_ref '/Omega0_Ts'], ...
    'Gain', 'P_nom.Omega0 * cfg.sim.Ts', 'Position', [120, 42, 220, 78]);
add_block('simulink/Sinks/Out1', [sub_ref '/theta_ref'], 'Position', [280, 50, 310, 70]);
h = add_line(sub_ref, 'k/1', 'Omega0_Ts/1'); set_param(h, 'Name', 'k');
h = add_line(sub_ref, 'Omega0_Ts/1', 'theta_ref/1'); set_param(h, 'Name', 'theta_ref');

%% 2. Actuator Subsystem: sat(u) -> discrete TF (1-alpha)/(z-alpha) -> a_k
sub_act = [mdl '/Actuator'];
add_block('simulink/Ports & Subsystems/Subsystem', sub_act, 'Position', [230, 430, 340, 490]);
clear_subsystem(sub_act);
add_block('simulink/Sources/In1', [sub_act '/u'], 'Position', [30, 50, 60, 70]);
add_block('simulink/Discontinuities/Saturation', [sub_act '/Sat_u'], ...
    'UpperLimit', 'cfg.sim.u_max', 'LowerLimit', '-cfg.sim.u_max', ...
    'Position', [110, 45, 145, 75]);
add_block('simulink/Discrete/Discrete Transfer Fcn', [sub_act '/Act_LPF'], ...
    'Numerator', '[1 - exp(-2*pi*P_true.fc*cfg.sim.Ts)]', ...
    'Denominator', '[1, -exp(-2*pi*P_true.fc*cfg.sim.Ts)]', ...
    'SampleTime', Ts_str, ...
    'Position', [200, 40, 330, 80]);
add_block('simulink/Sinks/Out1', [sub_act '/a_k'], 'Position', [390, 50, 420, 70]);
h = add_line(sub_act, 'u/1', 'Sat_u/1'); set_param(h, 'Name', 'u');
h = add_line(sub_act, 'Sat_u/1', 'Act_LPF/1'); set_param(h, 'Name', 'u_sat');
h = add_line(sub_act, 'Act_LPF/1', 'a_k/1'); set_param(h, 'Name', 'a_k');

%% 3. Plant Subsystem: Gain/Sum -> Omega; MATLAB Function (step_cond); Unit Delay r
sub_plt = [mdl '/Plant'];
add_block('simulink/Ports & Subsystems/Subsystem', sub_plt, 'Position', [420, 210, 540, 290]);
clear_subsystem(sub_plt);
add_block('simulink/Sources/In1', [sub_plt '/a_k'], 'Position', [30, 40, 60, 60]);
add_block('simulink/Sources/In1', [sub_plt '/dy_k'], 'Position', [30, 140, 60, 160]);
add_block('simulink/Sources/Constant', [sub_plt '/Omega0_Const'], ...
    'Value', 'P_nom.Omega0', 'SampleTime', Ts_str, 'Position', [30, 85, 90, 115]);
add_block('simulink/Math Operations/Sum', [sub_plt '/Sum_Om'], ...
    'Inputs', '++', 'Position', [130, 50, 155, 80]);
add_block('simulink/Math Operations/Gain', [sub_plt '/Gain_Eps'], ...
    'Gain', '1 + P_true.eps', 'Position', [190, 47, 260, 83]);

% MATLAB Function block calling step_cond
blk_pfcn = [sub_plt '/StepCond_Plant'];
add_block('simulink/User-Defined Functions/MATLAB Function', blk_pfcn, ...
    'Position', [310, 45, 430, 155]);
set_mlfcn_code(blk_pfcn, [ ...
    'function r_next = step_plant(r, Omega, dy, P_true, Ts)' newline ...
    'r_next = step_cond(r, Omega, P_true.dw, dy, P_true, Ts);' newline ...
    'end']);
add_mlfcn_param(blk_pfcn, 'P_true', 'P_true');
add_mlfcn_param(blk_pfcn, 'Ts', Ts_str);

add_block('simulink/Discrete/Unit Delay', [sub_plt '/Rho_Delay'], ...
    'InitialCondition', 'cfg.sim.r0', 'SampleTime', Ts_str, ...
    'Position', [470, 80, 510, 120]);
add_block('simulink/Sinks/Out1', [sub_plt '/r_k'], 'Position', [570, 90, 600, 110]);

h = add_line(sub_plt, 'a_k/1', 'Sum_Om/1'); set_param(h, 'Name', 'a_k');
add_line(sub_plt, 'Omega0_Const/1', 'Sum_Om/2');
h = add_line(sub_plt, 'Sum_Om/1', 'Gain_Eps/1'); set_param(h, 'Name', 'Omega_nom');
h = add_line(sub_plt, 'Gain_Eps/1', 'StepCond_Plant/2'); set_param(h, 'Name', 'Omega_k');
h = add_line(sub_plt, 'dy_k/1', 'StepCond_Plant/3'); set_param(h, 'Name', 'dy_k');
h = add_line(sub_plt, 'StepCond_Plant/1', 'Rho_Delay/1'); set_param(h, 'Name', 'r_next');
h = add_line(sub_plt, 'Rho_Delay/1', 'StepCond_Plant/1'); set_param(h, 'Name', 'r_k');
add_line(sub_plt, 'Rho_Delay/1', 'r_k/1');

%% 4. Readout Subsystem: dy_k = sqrt(2*eta*Gphi)*z_k*Ts + dW_k
sub_ro = [mdl '/Readout'];
add_block('simulink/Ports & Subsystems/Subsystem', sub_ro, 'Position', [230, 210, 340, 280]);
clear_subsystem(sub_ro);
add_block('simulink/Sources/In1', [sub_ro '/r_k'], 'Position', [30, 40, 60, 60]);
add_block('simulink/Sources/In1', [sub_ro '/dW_k'], 'Position', [30, 110, 60, 130]);
add_block('simulink/Signal Routing/Selector', [sub_ro '/Sel_z'], ...
    'InputPortWidth', '3', 'Indices', '[3]', 'Position', [100, 35, 140, 65]);
add_block('simulink/Math Operations/Gain', [sub_ro '/Gain_kM_Ts'], ...
    'Gain', 'sqrt(2 * P_true.eta * P_true.Gphi) * cfg.sim.Ts', ...
    'Position', [180, 32, 300, 68]);
add_block('simulink/Math Operations/Sum', [sub_ro '/Sum_dy'], ...
    'Inputs', '++', 'Position', [340, 50, 365, 80]);
add_block('simulink/Sinks/Out1', [sub_ro '/dy_k'], 'Position', [410, 55, 440, 75]);

h = add_line(sub_ro, 'r_k/1', 'Sel_z/1'); set_param(h, 'Name', 'r_k');
h = add_line(sub_ro, 'Sel_z/1', 'Gain_kM_Ts/1'); set_param(h, 'Name', 'z_k');
h = add_line(sub_ro, 'Gain_kM_Ts/1', 'Sum_dy/1'); set_param(h, 'Name', 'sig_k');
h = add_line(sub_ro, 'dW_k/1', 'Sum_dy/2'); set_param(h, 'Name', 'dW_k');
h = add_line(sub_ro, 'Sum_dy/1', 'dy_k/1'); set_param(h, 'Name', 'dy_k');

%% 5. LoopDelay Subsystem: Delay block of length N_true + 1
sub_del = [mdl '/LoopDelay'];
add_block('simulink/Ports & Subsystems/Subsystem', sub_del, 'Position', [420, 320, 520, 370]);
clear_subsystem(sub_del);
add_block('simulink/Sources/In1', [sub_del '/dy_k'], 'Position', [30, 50, 60, 70]);
add_block('simulink/Discrete/Delay', [sub_del '/Delay_N_plus_1'], ...
    'DelayLength', 'round(P_true.tau / cfg.sim.Ts) + 1', ...
    'InitialCondition', '0', ...
    'SampleTime', Ts_str, ...
    'Position', [130, 40, 210, 80]);
add_block('simulink/Sinks/Out1', [sub_del '/dy_del'], 'Position', [270, 50, 300, 70]);

h = add_line(sub_del, 'dy_k/1', 'Delay_N_plus_1/1'); set_param(h, 'Name', 'dy_k');
h = add_line(sub_del, 'Delay_N_plus_1/1', 'dy_del/1'); set_param(h, 'Name', 'dy_del');

%% 6. PLL Subsystem (Section 6, visible blocks)
sub_pll = [mdl '/PLL'];
add_block('simulink/Ports & Subsystems/Subsystem', sub_pll, 'Position', [620, 110, 740, 190]);
clear_subsystem(sub_pll);
add_block('simulink/Sources/In1', [sub_pll '/k'], 'Position', [20, 40, 50, 60]);
add_block('simulink/Sources/In1', [sub_pll '/dy_del'], 'Position', [20, 140, 50, 160]);

% Valid gate: (jt >= 0) && (jb >= 0) => k >= max(N_true, N_nom) + 1
add_block('simulink/Logic and Bit Operations/Compare To Constant', [sub_pll '/Gate_Valid'], ...
    'relop', '>=', ...
    'const', 'max(round(P_true.tau/cfg.sim.Ts), round(P_nom.tau/cfg.sim.Ts)) + 1', ...
    'Position', [100, 35, 170, 65]);
add_block('simulink/Signal Attributes/Data Type Conversion', [sub_pll '/Gate_Dbl'], ...
    'OutDataTypeStr', 'double', ...
    'Position', [195, 35, 240, 65]);

% Record LPF: I_k = alpha * I_{k-1} + (1 - alpha) * (dy_del / Ts)
add_block('simulink/Math Operations/Gain', [sub_pll '/Inv_Ts'], ...
    'Gain', '(1 - exp(-2*pi*P_nom.fc*cfg.sim.Ts)) / cfg.sim.Ts', ...
    'Position', [110, 132, 200, 168]);
add_block('simulink/Discrete/Unit Delay', [sub_pll '/I_Delay'], ...
    'InitialCondition', '0', 'SampleTime', Ts_str, ...
    'Position', [260, 210, 295, 240]);
add_block('simulink/Math Operations/Gain', [sub_pll '/Alpha_Gain'], ...
    'Gain', 'exp(-2*pi*P_nom.fc*cfg.sim.Ts)', ...
    'Position', [180, 210, 230, 240]);
add_block('simulink/Math Operations/Sum', [sub_pll '/Sum_LPF'], ...
    'Inputs', '++', 'Position', [240, 140, 265, 170]);
add_block('simulink/Math Operations/Product', [sub_pll '/Gate_I'], ...
    'Position', [300, 135, 330, 170]);

% Reference sine: sin(Omega0 * jb * Ts - lag), jb = k - N_nom - 1
add_block('simulink/Sources/Constant', [sub_pll '/N_nom_p1'], ...
    'Value', 'round(P_nom.tau/cfg.sim.Ts) + 1', 'SampleTime', Ts_str, ...
    'Position', [80, 275, 140, 305]);
add_block('simulink/Math Operations/Sum', [sub_pll '/Calc_jb'], ...
    'Inputs', '+-', 'Position', [170, 265, 195, 295]);
add_block('simulink/Math Operations/Gain', [sub_pll '/Omega0_Ts'], ...
    'Gain', 'P_nom.Omega0 * cfg.sim.Ts', 'Position', [220, 265, 280, 295]);
add_block('simulink/Sources/Constant', [sub_pll '/Lag_Const'], ...
    'Value', 'angle((1-exp(-2*pi*P_nom.fc*cfg.sim.Ts))/(1-exp(-2*pi*P_nom.fc*cfg.sim.Ts)*exp(-1i*P_nom.Omega0*cfg.sim.Ts)))', ...
    'SampleTime', Ts_str, 'Position', [220, 320, 280, 350]);
add_block('simulink/Math Operations/Sum', [sub_pll '/Phase_Arg'], ...
    'Inputs', '++', 'Position', [310, 275, 335, 305]);
add_block('simulink/Math Operations/Trigonometric Function', [sub_pll '/Sin_Ref'], ...
    'Operator', 'sin', 'Position', [360, 275, 395, 305]);

% Mixer product and PLL gain
add_block('simulink/Math Operations/Product', [sub_pll '/Mixer'], ...
    'Position', [430, 175, 460, 210]);
add_block('simulink/Math Operations/Gain', [sub_pll '/PLL_Gain'], ...
    'Gain', 'F_ctrl * P_nom.Omega0 * 2 / (sqrt(2*P_nom.eta*P_nom.Gphi) * abs((1-exp(-2*pi*P_nom.fc*cfg.sim.Ts))/(1-exp(-2*pi*P_nom.fc*cfg.sim.Ts)*exp(-1i*P_nom.Omega0*cfg.sim.Ts))))', ...
    'Position', [490, 175, 570, 210]);
add_block('simulink/Math Operations/Product', [sub_pll '/Gate_Out'], ...
    'Position', [600, 155, 630, 190]);
add_block('simulink/Discontinuities/Saturation', [sub_pll '/Sat_PLL'], ...
    'UpperLimit', 'cfg.sim.u_max', 'LowerLimit', '-cfg.sim.u_max', ...
    'Position', [660, 158, 695, 188]);
add_block('simulink/Sinks/Out1', [sub_pll '/u_pll'], 'Position', [730, 163, 760, 183]);

h = add_line(sub_pll, 'k/1', 'Gate_Valid/1'); set_param(h, 'Name', 'k');
add_line(sub_pll, 'k/1', 'Calc_jb/1');
add_line(sub_pll, 'N_nom_p1/1', 'Calc_jb/2');
h = add_line(sub_pll, 'Calc_jb/1', 'Omega0_Ts/1'); set_param(h, 'Name', 'jb');
add_line(sub_pll, 'Omega0_Ts/1', 'Phase_Arg/1');
add_line(sub_pll, 'Lag_Const/1', 'Phase_Arg/2');
add_line(sub_pll, 'Phase_Arg/1', 'Sin_Ref/1');
h = add_line(sub_pll, 'dy_del/1', 'Inv_Ts/1'); set_param(h, 'Name', 'dy_del');
add_line(sub_pll, 'Inv_Ts/1', 'Sum_LPF/1');
add_line(sub_pll, 'I_Delay/1', 'Alpha_Gain/1');
add_line(sub_pll, 'Alpha_Gain/1', 'Sum_LPF/2');
add_line(sub_pll, 'Sum_LPF/1', 'Gate_I/2');
add_line(sub_pll, 'Gate_Valid/1', 'Gate_Dbl/1');
h = add_line(sub_pll, 'Gate_Dbl/1', 'Gate_I/1'); set_param(h, 'Name', 'valid');
h = add_line(sub_pll, 'Gate_I/1', 'I_Delay/1'); set_param(h, 'Name', 'I_lpf');
add_line(sub_pll, 'Gate_I/1', 'Mixer/1');
h = add_line(sub_pll, 'Sin_Ref/1', 'Mixer/2'); set_param(h, 'Name', 'sin_ref');
add_line(sub_pll, 'Mixer/1', 'PLL_Gain/1');
add_line(sub_pll, 'Gate_Dbl/1', 'Gate_Out/1');
add_line(sub_pll, 'PLL_Gain/1', 'Gate_Out/2');
add_line(sub_pll, 'Gate_Out/1', 'Sat_PLL/1');
h = add_line(sub_pll, 'Sat_PLL/1', 'u_pll/1'); set_param(h, 'Name', 'u_pll');

%% 7. CommandBuffer Subsystem (length N_nom + 1)
sub_cb = [mdl '/CommandBuffer'];
add_block('simulink/Ports & Subsystems/Subsystem', sub_cb, 'Position', [620, 420, 740, 490]);
clear_subsystem(sub_cb);
add_block('simulink/Sources/In1', [sub_cb '/u_k'], 'Position', [30, 120, 60, 140]);
add_block('simulink/Discrete/Unit Delay', [sub_cb '/Buf_Delay'], ...
    'InitialCondition', 'zeros(round(P_nom.tau/cfg.sim.Ts) + 1, 1)', ...
    'SampleTime', Ts_str, 'Position', [120, 40, 170, 80]);
add_block('simulink/Signal Routing/Selector', [sub_cb '/Sel_u_jb'], ...
    'InputPortWidth', 'round(P_nom.tau/cfg.sim.Ts) + 1', ...
    'Indices', '[1]', 'Position', [240, 20, 290, 50]);
add_block('simulink/Signal Routing/Selector', [sub_cb '/Sel_u_rest'], ...
    'InputPortWidth', 'round(P_nom.tau/cfg.sim.Ts) + 1', ...
    'Indices', '2:(round(P_nom.tau/cfg.sim.Ts) + 1)', 'Position', [240, 80, 290, 110]);
add_block('simulink/Signal Routing/Mux', [sub_cb '/Concat_Buf'], ...
    'Inputs', '2', 'Position', [340, 110, 350, 150]);
add_block('simulink/Sinks/Out1', [sub_cb '/u_jb'], 'Position', [390, 25, 420, 45]);
add_block('simulink/Sinks/Out1', [sub_cb '/u_rest'], 'Position', [390, 85, 420, 105]);

h = add_line(sub_cb, 'Buf_Delay/1', 'Sel_u_jb/1'); set_param(h, 'Name', 'buf_k');
add_line(sub_cb, 'Buf_Delay/1', 'Sel_u_rest/1');
h = add_line(sub_cb, 'Sel_u_jb/1', 'u_jb/1'); set_param(h, 'Name', 'u_jb');
h = add_line(sub_cb, 'Sel_u_rest/1', 'u_rest/1'); set_param(h, 'Name', 'u_rest');
add_line(sub_cb, 'Sel_u_rest/1', 'Concat_Buf/1');
h = add_line(sub_cb, 'u_k/1', 'Concat_Buf/2'); set_param(h, 'Name', 'u_k');
h = add_line(sub_cb, 'Concat_Buf/1', 'Buf_Delay/1'); set_param(h, 'Name', 'buf_next');

%% 8. Filter Subsystem (Section 7.1, states in Unit Delays)
sub_flt = [mdl '/Filter'];
add_block('simulink/Ports & Subsystems/Subsystem', sub_flt, 'Position', [620, 240, 740, 330]);
clear_subsystem(sub_flt);
add_block('simulink/Sources/In1', [sub_flt '/k'], 'Position', [20, 30, 50, 50]);
add_block('simulink/Sources/In1', [sub_flt '/dy_del'], 'Position', [20, 90, 50, 110]);
add_block('simulink/Sources/In1', [sub_flt '/u_jb'], 'Position', [20, 150, 50, 170]);

blk_ffcn = [sub_flt '/Filter_Step'];
add_block('simulink/User-Defined Functions/MATLAB Function', blk_ffcn, ...
    'Position', [150, 40, 310, 180]);
set_mlfcn_code(blk_ffcn, [ ...
    'function [r_hat_next, a_hat_next] = filter_step(k, dy_del, u_jb, r_hat_prev, a_hat_prev, P_nom, P_true, Ts)' newline ...
    'N_true = round(P_true.tau / Ts);' newline ...
    'N_nom  = round(P_nom.tau  / Ts);' newline ...
    'jt = k - N_true - 1;' newline ...
    'jb = k - N_nom  - 1;' newline ...
    'alpha_nom = exp(-2 * pi * P_nom.fc * Ts);' newline ...
    'if jb >= 0' newline ...
    '    if jt >= 0' newline ...
    '        r_hat_next = step_cond(r_hat_prev, P_nom.Omega0 + a_hat_prev, 0, dy_del, P_nom, Ts);' newline ...
    '    else' newline ...
    '        r_hat_next = step_det(r_hat_prev, P_nom.Omega0 + a_hat_prev, 0, P_nom, Ts);' newline ...
    '    end' newline ...
    '    a_hat_next = alpha_nom * a_hat_prev + (1 - alpha_nom) * u_jb;' newline ...
    'else' newline ...
    '    r_hat_next = r_hat_prev;' newline ...
    '    a_hat_next = a_hat_prev;' newline ...
    'end' newline ...
    'end']);
add_mlfcn_param(blk_ffcn, 'P_nom', 'P_nom');
add_mlfcn_param(blk_ffcn, 'P_true', 'P_true');
add_mlfcn_param(blk_ffcn, 'Ts', Ts_str);

add_block('simulink/Discrete/Unit Delay', [sub_flt '/RhoHat_Delay'], ...
    'InitialCondition', 'cfg.sim.r0', 'SampleTime', Ts_str, ...
    'Position', [370, 55, 410, 95]);
add_block('simulink/Discrete/Unit Delay', [sub_flt '/AHat_Delay'], ...
    'InitialCondition', '0', 'SampleTime', Ts_str, ...
    'Position', [370, 125, 410, 165]);
add_block('simulink/Sinks/Out1', [sub_flt '/r_hat'], 'Position', [480, 65, 510, 85]);
add_block('simulink/Sinks/Out1', [sub_flt '/a_hat'], 'Position', [480, 135, 510, 155]);

add_line(sub_flt, 'k/1', 'Filter_Step/1');
add_line(sub_flt, 'dy_del/1', 'Filter_Step/2');
add_line(sub_flt, 'u_jb/1', 'Filter_Step/3');
h = add_line(sub_flt, 'Filter_Step/1', 'RhoHat_Delay/1'); set_param(h, 'Name', 'r_hat_new');
h = add_line(sub_flt, 'Filter_Step/2', 'AHat_Delay/1'); set_param(h, 'Name', 'a_hat_new');
add_line(sub_flt, 'RhoHat_Delay/1', 'Filter_Step/4');
add_line(sub_flt, 'AHat_Delay/1', 'Filter_Step/5');
add_line(sub_flt, 'Filter_Step/1', 'r_hat/1');
add_line(sub_flt, 'Filter_Step/2', 'a_hat/1');

%% 9. Predictor Subsystem (Section 7.2)
sub_prd = [mdl '/Predictor'];
add_block('simulink/Ports & Subsystems/Subsystem', sub_prd, 'Position', [790, 240, 910, 330]);
clear_subsystem(sub_prd);
add_block('simulink/Sources/In1', [sub_prd '/k'], 'Position', [20, 30, 50, 50]);
add_block('simulink/Sources/In1', [sub_prd '/r_hat'], 'Position', [20, 80, 50, 100]);
add_block('simulink/Sources/In1', [sub_prd '/a_hat'], 'Position', [20, 130, 50, 150]);
add_block('simulink/Sources/In1', [sub_prd '/u_rest'], 'Position', [20, 180, 50, 200]);

blk_prdfcn = [sub_prd '/Predict_Step'];
add_block('simulink/User-Defined Functions/MATLAB Function', blk_prdfcn, ...
    'Position', [130, 35, 310, 195]);
set_mlfcn_code(blk_prdfcn, [ ...
    'function [p, ap] = predict_step(k, r_hat, a_hat, u_rest, P_nom, Ts)' newline ...
    'N_nom = round(P_nom.tau / Ts);' newline ...
    'alpha_nom = exp(-2 * pi * P_nom.fc * Ts);' newline ...
    'p  = r_hat;' newline ...
    'ap = a_hat;' newline ...
    'n_steps = min(k, N_nom);' newline ...
    'for idx = 1:n_steps' newline ...
    '    u_m = u_rest(N_nom - n_steps + idx);' newline ...
    '    p   = step_det(p, P_nom.Omega0 + ap, 0, P_nom, Ts);' newline ...
    '    ap  = alpha_nom * ap + (1 - alpha_nom) * u_m;' newline ...
    'end' newline ...
    'end']);
add_mlfcn_param(blk_prdfcn, 'P_nom', 'P_nom');
add_mlfcn_param(blk_prdfcn, 'Ts', Ts_str);

add_block('simulink/Sinks/Out1', [sub_prd '/p'], 'Position', [370, 75, 400, 95]);
add_block('simulink/Sinks/Out1', [sub_prd '/ap'], 'Position', [370, 145, 400, 165]);

add_line(sub_prd, 'k/1', 'Predict_Step/1');
add_line(sub_prd, 'r_hat/1', 'Predict_Step/2');
add_line(sub_prd, 'a_hat/1', 'Predict_Step/3');
add_line(sub_prd, 'u_rest/1', 'Predict_Step/4');
h = add_line(sub_prd, 'Predict_Step/1', 'p/1'); set_param(h, 'Name', 'p');
h = add_line(sub_prd, 'Predict_Step/2', 'ap/1'); set_param(h, 'Name', 'ap');

%% 10. PhaseError Subsystem (Section 7.3)
sub_pe = [mdl '/PhaseError'];
add_block('simulink/Ports & Subsystems/Subsystem', sub_pe, 'Position', [960, 180, 1070, 240]);
clear_subsystem(sub_pe);
add_block('simulink/Sources/In1', [sub_pe '/p'], 'Position', [20, 40, 50, 60]);
add_block('simulink/Sources/In1', [sub_pe '/theta_ref'], 'Position', [20, 110, 50, 130]);

blk_pefcn = [sub_pe '/Calc_PhaseError'];
add_block('simulink/User-Defined Functions/MATLAB Function', blk_pefcn, ...
    'Position', [120, 35, 270, 135]);
set_mlfcn_code(blk_pefcn, [ ...
    'function e = calc_phase_error(p, theta_ref)' newline ...
    'theta_p = atan2(-p(2), p(3));' newline ...
    'e_raw   = theta_p - theta_ref;' newline ...
    'e       = atan2(sin(e_raw), cos(e_raw));' newline ...
    'end']);
add_block('simulink/Sinks/Out1', [sub_pe '/e'], 'Position', [330, 75, 360, 95]);

add_line(sub_pe, 'p/1', 'Calc_PhaseError/1');
add_line(sub_pe, 'theta_ref/1', 'Calc_PhaseError/2');
h = add_line(sub_pe, 'Calc_PhaseError/1', 'e/1'); set_param(h, 'Name', 'e');

%% 11. LQI Subsystem (Sections 7.4 & 7.5: Gain, Sum, Saturation, Unit Delay q with anti-windup)
sub_lqi = [mdl '/LQI'];
add_block('simulink/Ports & Subsystems/Subsystem', sub_lqi, 'Position', [1120, 230, 1240, 310]);
clear_subsystem(sub_lqi);
add_block('simulink/Sources/In1', [sub_lqi '/e'], 'Position', [20, 40, 50, 60]);
add_block('simulink/Sources/In1', [sub_lqi '/ap'], 'Position', [20, 100, 50, 120]);

add_block('simulink/Math Operations/Gain', [sub_lqi '/K1_e'], ...
    'Gain', 'Kg_ctrl(1)', 'Position', [110, 35, 175, 65]);
add_block('simulink/Math Operations/Gain', [sub_lqi '/K2_ap'], ...
    'Gain', 'Kg_ctrl(2)', 'Position', [110, 95, 175, 125]);
add_block('simulink/Discrete/Unit Delay', [sub_lqi '/q_Delay'], ...
    'InitialCondition', '0', 'SampleTime', Ts_str, ...
    'Position', [110, 175, 145, 205]);
add_block('simulink/Math Operations/Gain', [sub_lqi '/K3_q'], ...
    'Gain', 'Kg_ctrl(3)', 'Position', [180, 175, 245, 205]);
add_block('simulink/Math Operations/Sum', [sub_lqi '/Sum_Ctrl'], ...
    'Inputs', '---', 'Position', [290, 80, 320, 130]);
add_block('simulink/Discontinuities/Saturation', [sub_lqi '/Sat_LQI'], ...
    'UpperLimit', 'cfg.sim.u_max', 'LowerLimit', '-cfg.sim.u_max', ...
    'Position', [370, 90, 405, 120]);

% Anti-windup update for q
blk_aw = [sub_lqi '/AntiWindup'];
add_block('simulink/User-Defined Functions/MATLAB Function', blk_aw, ...
    'Position', [270, 240, 430, 330]);
set_mlfcn_code(blk_aw, [ ...
    'function q_next = anti_windup(q_k, e, raw, Kg3, u_max, Ts)' newline ...
    'if (abs(raw) <= u_max) || (raw * (-Kg3 * e) < 0)' newline ...
    '    q_next = q_k + Ts * e;' newline ...
    'else' newline ...
    '    q_next = q_k;' newline ...
    'end' newline ...
    'end']);
add_mlfcn_param(blk_aw, 'Kg3', 'Kg_ctrl(3)');
add_mlfcn_param(blk_aw, 'u_max', 'cfg.sim.u_max');
add_mlfcn_param(blk_aw, 'Ts', Ts_str);

add_block('simulink/Sinks/Out1', [sub_lqi '/u_lqi'], 'Position', [460, 95, 490, 115]);

h = add_line(sub_lqi, 'e/1', 'K1_e/1'); set_param(h, 'Name', 'e');
h = add_line(sub_lqi, 'ap/1', 'K2_ap/1'); set_param(h, 'Name', 'ap');
add_line(sub_lqi, 'K1_e/1', 'Sum_Ctrl/1');
add_line(sub_lqi, 'K2_ap/1', 'Sum_Ctrl/2');
add_line(sub_lqi, 'q_Delay/1', 'K3_q/1');
add_line(sub_lqi, 'K3_q/1', 'Sum_Ctrl/3');
h = add_line(sub_lqi, 'Sum_Ctrl/1', 'Sat_LQI/1'); set_param(h, 'Name', 'raw');
h = add_line(sub_lqi, 'Sat_LQI/1', 'u_lqi/1'); set_param(h, 'Name', 'u_lqi');

add_line(sub_lqi, 'q_Delay/1', 'AntiWindup/1');
add_line(sub_lqi, 'e/1', 'AntiWindup/2');
add_line(sub_lqi, 'Sum_Ctrl/1', 'AntiWindup/3');
h = add_line(sub_lqi, 'AntiWindup/1', 'q_Delay/1'); set_param(h, 'Name', 'q_next');

%% 12. ModeSelect (Multiport Switch: 0=open, 1=PLL, 2=LQI)
add_block('simulink/Sources/Constant', [mdl '/Mode_Const'], ...
    'Value', 'sim_mode', 'SampleTime', Ts_str, ...
    'Position', [1280, 340, 1340, 370]);
add_block('simulink/Sources/Constant', [mdl '/Open_Zero'], ...
    'Value', '0', 'SampleTime', Ts_str, ...
    'Position', [1280, 390, 1320, 415]);
add_block('simulink/Signal Routing/Multiport Switch', [mdl '/ModeSelect'], ...
    'DataPortOrder', 'Zero-based contiguous', ...
    'Inputs', '3', ...
    'Position', [1390, 360, 1435, 450]);

add_line(mdl, 'Mode_Const/1', 'ModeSelect/1');
add_line(mdl, 'Open_Zero/1', 'ModeSelect/2');

%% 13. Scopes & Logging Subsystem
sub_log = [mdl '/Logging'];
add_block('simulink/Ports & Subsystems/Subsystem', sub_log, 'Position', [1120, 50, 1240, 150]);
clear_subsystem(sub_log);
add_block('simulink/Sources/In1', [sub_log '/r_k'], 'Position', [20, 30, 50, 50]);
add_block('simulink/Sources/In1', [sub_log '/theta_ref'], 'Position', [20, 80, 50, 100]);
add_block('simulink/Sources/In1', [sub_log '/e'], 'Position', [20, 130, 50, 150]);
add_block('simulink/Sources/In1', [sub_log '/u'], 'Position', [20, 180, 50, 200]);
add_block('simulink/Sources/In1', [sub_log '/a_k'], 'Position', [20, 230, 50, 250]);
add_block('simulink/Sources/In1', [sub_log '/r_hat'], 'Position', [20, 280, 50, 300]);

add_block('simulink/Signal Routing/Selector', [sub_log '/Sel_z'], ...
    'InputPortWidth', '3', 'Indices', '[3]', 'Position', [100, 25, 140, 55]);
add_block('simulink/Math Operations/Trigonometric Function', [sub_log '/Cos_Ref'], ...
    'Operator', 'cos', 'Position', [100, 75, 140, 105]);
add_block('simulink/Signal Routing/Mux', [sub_log '/Mux_z'], ...
    'Inputs', '2', 'Position', [190, 40, 200, 80]);
add_block('simulink/Sinks/Scope', [sub_log '/Scope_z_ref'], 'Position', [250, 40, 285, 75]);
add_block('simulink/Sinks/Scope', [sub_log '/Scope_e'], 'Position', [250, 125, 285, 155]);
add_block('simulink/Sinks/Scope', [sub_log '/Scope_u_a'], 'Position', [250, 185, 285, 220]);
add_block('simulink/Signal Routing/Mux', [sub_log '/Mux_ua'], ...
    'Inputs', '2', 'Position', [190, 185, 200, 225]);
add_block('simulink/Sinks/Scope', [sub_log '/Scope_rho_hat'], 'Position', [250, 275, 285, 305]);

add_block('simulink/Sinks/To Workspace', [sub_log '/Log_z'], ...
    'VariableName', 'z_slx', 'SaveFormat', 'Array', 'SampleTime', Ts_str, ...
    'Position', [340, 25, 410, 50]);
add_block('simulink/Sinks/To Workspace', [sub_log '/Log_u'], ...
    'VariableName', 'u_slx', 'SaveFormat', 'Array', 'SampleTime', Ts_str, ...
    'Position', [340, 165, 410, 190]);
add_block('simulink/Sinks/To Workspace', [sub_log '/Log_e'], ...
    'VariableName', 'e_slx', 'SaveFormat', 'Array', 'SampleTime', Ts_str, ...
    'Position', [340, 120, 410, 145]);

add_line(sub_log, 'r_k/1', 'Sel_z/1');
add_line(sub_log, 'theta_ref/1', 'Cos_Ref/1');
add_line(sub_log, 'Sel_z/1', 'Mux_z/1');
add_line(sub_log, 'Cos_Ref/1', 'Mux_z/2');
add_line(sub_log, 'Mux_z/1', 'Scope_z_ref/1');
add_line(sub_log, 'Sel_z/1', 'Log_z/1');
add_line(sub_log, 'e/1', 'Scope_e/1');
add_line(sub_log, 'e/1', 'Log_e/1');
add_line(sub_log, 'u/1', 'Mux_ua/1');
add_line(sub_log, 'a_k/1', 'Mux_ua/2');
add_line(sub_log, 'Mux_ua/1', 'Scope_u_a/1');
add_line(sub_log, 'u/1', 'Log_u/1');
add_line(sub_log, 'r_hat/1', 'Scope_rho_hat/1');

%% Top-level wiring with named signals
add_line(mdl, 'k_Delay/1', 'Reference/1');
add_line(mdl, 'k_Delay/1', 'PLL/1');
add_line(mdl, 'k_Delay/1', 'Filter/1');
add_line(mdl, 'k_Delay/1', 'Predictor/1');

h = add_line(mdl, 'Reference/1', 'PhaseError/2'); set_param(h, 'Name', 'theta_ref');
add_line(mdl, 'Reference/1', 'Logging/2');

h = add_line(mdl, 'Actuator/1', 'Plant/1'); set_param(h, 'Name', 'a_k');
add_line(mdl, 'Actuator/1', 'Logging/5');

h = add_line(mdl, 'dW_Source/1', 'Readout/2'); set_param(h, 'Name', 'dW_k');
h = add_line(mdl, 'Plant/1', 'Readout/1'); set_param(h, 'Name', 'r_k');
add_line(mdl, 'Plant/1', 'Logging/1');

h = add_line(mdl, 'Readout/1', 'Plant/2'); set_param(h, 'Name', 'dy_k');
add_line(mdl, 'Readout/1', 'LoopDelay/1');

h = add_line(mdl, 'LoopDelay/1', 'PLL/2'); set_param(h, 'Name', 'dy_del');
add_line(mdl, 'LoopDelay/1', 'Filter/2');

h = add_line(mdl, 'CommandBuffer/1', 'Filter/3'); set_param(h, 'Name', 'u_jb');
h = add_line(mdl, 'CommandBuffer/2', 'Predictor/4'); set_param(h, 'Name', 'u_rest');

h = add_line(mdl, 'Filter/1', 'Predictor/2'); set_param(h, 'Name', 'r_hat');
add_line(mdl, 'Filter/1', 'Logging/6');
h = add_line(mdl, 'Filter/2', 'Predictor/3'); set_param(h, 'Name', 'a_hat');

h = add_line(mdl, 'Predictor/1', 'PhaseError/1'); set_param(h, 'Name', 'p');
h = add_line(mdl, 'Predictor/2', 'LQI/2'); set_param(h, 'Name', 'ap');

h = add_line(mdl, 'PhaseError/1', 'LQI/1'); set_param(h, 'Name', 'e');
add_line(mdl, 'PhaseError/1', 'Logging/3');

h = add_line(mdl, 'PLL/1', 'ModeSelect/3'); set_param(h, 'Name', 'u_pll');
h = add_line(mdl, 'LQI/1', 'ModeSelect/4'); set_param(h, 'Name', 'u_lqi');

h = add_line(mdl, 'ModeSelect/1', 'Actuator/1'); set_param(h, 'Name', 'u_k');
add_line(mdl, 'ModeSelect/1', 'CommandBuffer/1');
add_line(mdl, 'ModeSelect/1', 'Logging/4');

save_system(mdl);
fprintf('Built and saved %s.slx\n', mdl);

%% Export readable diagrams of top level and each subsystem (Section 13.8)
if ~isfolder('figures')
    mkdir('figures');
end
subsystems = {'', '/Reference', '/Actuator', '/Plant', '/Readout', '/LoopDelay', ...
              '/PLL', '/CommandBuffer', '/Filter', '/Predictor', '/PhaseError', '/LQI', '/Logging'};
for i = 1:length(subsystems)
    sys_path = [mdl subsystems{i}];
    if isempty(subsystems{i})
        fname = 'figures/slx_top';
    else
        fname = ['figures/slx_' strrep(subsystems{i}(2:end), '/', '_')];
    end
    open_system(sys_path);
    print(['-s' sys_path], '-dpng', ['-r' num2str(cfg.slx.fig_dpi)], [fname '.png']);
    print(['-s' sys_path], '-dpdf', '-bestfit', [fname '.pdf']);
end
close_system(mdl, 0);
fprintf('Exported Simulink diagrams to figures/slx_*.{png,pdf}\n');
end

function clear_subsystem(sub)
blks = find_system(sub, 'SearchDepth', 1, 'LookUnderMasks', 'all');
for i = 1:length(blks)
    if ~strcmp(blks{i}, sub)
        delete_block(blks{i});
    end
end
lns = find_system(sub, 'FindAll', 'on', 'SearchDepth', 1, 'Type', 'line');
for i = 1:length(lns)
    delete_line(lns(i));
end
end

function set_mlfcn_code(blk, code_str)
rt = sfroot();
chart = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk);
chart.Script = code_str;
end

function add_mlfcn_param(blk, name, expr)
rt = sfroot();
chart = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk);
d = chart.find('-isa', 'Stateflow.Data', 'Name', name);
if isempty(d)
    d = Stateflow.Data(chart);
    d.Name = name;
end
d.Scope = 'Parameter';
d.Tunable = true;
% MATLAB Function parameter resolves from base/model workspace
assignin('base', name, evalin('base', expr));
end
