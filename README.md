# Robust Quantum Optimal Feedback Control of a Superconducting Qubit

MATLAB and Simulink implementation comparing a baseline proportional feedback PLL (Controller A) against a quantum filter + delay predictor + discrete LQI controller (Controller B) for phase-locking a driven qubit's Rabi oscillation under delayed, noisy continuous measurement.

## How to Run

1. Open MATLAB in this directory (`c:\Users\Sridatta\Documents\qubit-quantum-feedback-control`).
2. Run the full pipeline:
   ```matlab
   main
   ```
   Or run individual stages in order:
   - `addpath('tests'); run_tests(8);` — Acceptance tests T1–T8
   - `tune;` — Grid-search tuning for Controllers A and B (saves `tuned.mat`)
   - `build_model;` — Programmatically builds `qubit_loop.slx` and exports subsystem diagrams
   - `run_T9;` — Verifies Simulink (`qubit_loop.slx`) matches `simulate.m` within `1e-9`
   - `run_experiments;` — Runs E1–E8 (`M = 500`) and saves `results/*.mat`
   - `make_figures;` — Generates PNG and PDF figures in `figures/` from saved results
   - `run_T10;` — Verifies open-loop gain calibration (`calibrate_eps`) within `0.5%`
   - `run_calibrated_experiments; make_calibrated_figures;` — Reruns E3 & E8 with `calibrate_eps` compensation (`results/E3_E8_cal.mat`, `fig10`–`fig11`)
   - `run_E9;` — Compares LQI, P-only, and bang-bang (`-u_max*sign(e)`) with identical filter/predictor (`results/E9.mat`)

## Requirements

- MATLAB (tested on R2025b)
- Control System Toolbox (`dlqr`)
- Simulink (`qubit_loop.slx`, `build_model.m`, `run_T9`)
- Parallel Computing Toolbox (optional; RNG uses `Threefry` substreams so results are `parfor`-invariant)

## Model Assumptions and Known Limitations

- **Physical approximations (not modelled)**: thermal excitation, qubit levels above `|1>`, cavity/resonator dynamics, amplifier/ADC effects beyond white Gaussian measurement noise, and signal quantization. Because the experimental paper (Vijay et al., *Nature* 490, 77, 2012) observed significant excited-state population, this model is not expected to reproduce its exact experimental numbers.
- **LQI design model**: The discrete LQI gain `Kg` is designed on a delay-free, linearized rotating-frame engineering model (`e' = a`, `a' = 2*pi*fc*(u - a)`, `q' = e`) treating measurement back-action and relaxation as disturbances, rather than a linearization of the full stochastic master equation (SME).
- **Efficiency convention**: Environmental dephasing `gu` is modelled explicitly in the qubit dynamics, so the continuous measurement record uses the detector efficiency `eta_det = 0.46` (`eta_tot = 0.40` is used only for the initial PLL gain estimate `F0`).
- **Design choices (`[CHOICE]`)**: All numerical design choices (time step `Ts = 5 ns`, first-order actuator/record LPF, `t_skip = 10 us`, `u_max = 0.2*Omega0`, `e_max = 0.2 rad`, `Ti`, tuning grids, sweep ranges, Monte Carlo sample counts, and test tolerances) are tagged `[CHOICE]` in `config.m`.
