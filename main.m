% MAIN  End-to-end execution script: tests -> tune -> build_model -> T9 -> experiments -> figures.
clear; clc;
addpath('tests');

fprintf('Step 1: Acceptance tests T1-T8...\n');
run_tests(8);

fprintf('\nStep 2: Tuning PLL (A) and LQI (B)...\n');
tune();

fprintf('\nStep 3: Building Simulink model and running T9...\n');
build_model();
run_T9();

fprintf('\nStep 4: Running experiments E1-E8...\n');
run_experiments();

fprintf('\nStep 5: Generating figures...\n');
make_figures();

fprintf('\nPipeline complete.\n');
