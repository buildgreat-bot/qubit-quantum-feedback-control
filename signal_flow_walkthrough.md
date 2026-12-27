# From Microwave Pulse to Quantum Feedback: Complete Signal-Flow Walkthrough

---

## 1. The Big Picture: What Are We Trying to Do?

Imagine pushing a child on a swing in the dark. You want the swing to stay perfectly in sync with a metronome ticking 3 million times per second ($\Omega_0 = 2\pi \times 3\text{ MHz}$).
- **The Qubit** is the swing. A continuous microwave drive makes its quantum state spin in a circle (a **Rabi oscillation**) between ground state $|0\rangle$ ($z=+1$) and excited state $|1\rangle$ ($z=-1$).
- **The Problem:** The environment and the measurement itself randomly jiggle the qubit's phase (**decoherence** and **quantum back-action**). Left alone (**Open Loop**), the qubit drifts completely out of sync with the metronome within a few microseconds ($D = -0.0104$).
- **The Twist (The Hard Part):** You can only watch the qubit through a **noisy, blurry camera** (quantum efficiency $\eta = 0.46$ plus white noise $dW_k$) whose video feed arrives **late**—delayed by $\tau = 250\text{ ns}$ (which is **three-quarters of a full swing**!).

If you react to 250 ns-old news as if it were happening *right now*, you push the swing at the wrong time and wreck it.
So this project builds and compares two feedback engines:
1. **Controller A (Baseline PLL):** Classical analog-style Phase-Locked Loop—filters the delayed signal, multiplies by a reference sine wave, and nudges the microwave frequency.
2. **Controller B (Proposed Quantum Filter + Predictor + LQI):** Uses quantum physics to **reconstruct** the qubit's hidden state 250 ns ago, **fast-forwards** it to the present using the commands we already sent, and computes an **optimal LQI** control correction.

```mermaid
flowchart LR
    REF["0. Reference<br/>theta_ref = Omega0*k*Ts"] --> PE["6. Phase Error<br/>e = wrap(theta_p - theta_ref)"]
    CMD["7. Controller<br/>A: PLL or B: LQI"] -->|"u_k (saturated)"| ACT["1. Actuator LPF<br/>a_{k+1} = alpha*a_k + (1-alpha)*u_k"]
    ACT -->|"a_k (MHz shift)"| PLT["2. Quantum Plant<br/>Rabi drive + decoherence + back-action"]
    PLT -->|"z_k"| RO["3. Readout Channel<br/>dy_k = kM*z_k*Ts + dW_k"]
    RO -->|"dy_k"| DEL["4. Loop Delay<br/>250 ns = 50+1 steps"]
    DEL -->|"dy_{k-51}"| PLL["7A. PLL Mixer & LPF"]
    DEL -->|"dy_{k-51}"| FLT["5a. Quantum Filter<br/>reconstructs rho_hat at k-50"]
    CMD -->|"u_hist"| BUF["Command Buffer<br/>last 51 commands"]
    BUF -->|"u_{k-51}"| FLT
    BUF -->|"u_{k-50..k-1}"| PRD["5b. Delay Predictor<br/>fast-forwards rho_hat to t_k"]
    FLT -->|"rho_hat, a_hat"| PRD
    PRD -->|"p_k, a_p"| PE
    PE -->|"e_k"| LQI["7B. LQI + Anti-Windup"]
    LQI -->|"u_k"| CMD
    PLL -->|"u_k"| CMD
```

**Actual Simulink Top-Level Architecture (`qubit_loop.slx`):**

![Top-Level Simulink Model](figures/slx_top.png)

---

## 2. Master Parameter Tagging Guide

Every number in [config.m](config.m) carries one of three tags:
- **`[PAPER]`**: Taken directly from Vijay et al., *Nature* **490**, 77 (2012) (`arXiv:1205.5591`).
- **`[DERIVED]`**: Computed mathematically from other parameters (no freedom).
- **`[CHOICE]`**: An engineering design decision of this simulation/controller—**not** a physical law of nature.

> **Note — What is NOT modelled (and why):** Thermal excitation, qubit levels above $|1\rangle$, microwave cavity dynamics, amplifier/ADC nonlinearities beyond white Gaussian noise, and quantization are omitted. Because the real 2012 experiment observed significant excited-state population, unmodelled thermal population (alongside cavity and readout effects) is a **likely contributor** to the gap between our idealized two-level model ($D_B = 0.5602$) and the paper's experimental $D = 0.45$, though we have not simulated thermal excitation here to prove its exact contribution.

---

## 3. Stage-by-Stage Signal Flow

### Stage 0: The Deterministic Reference (The Metronome)
- **Files:** [config.m](config.m), [metrics.m](metrics.m), Simulink `Reference` subsystem in [build_model.m](build_model.m)
- **What is happening:** At discrete time step $k$ ($t_k = k T_s$), we generate the ideal target angle the qubit *should* have:
  $$\theta_{\text{ref}}(t_k) = \Omega_0 t_k, \qquad \vec{r}_{\text{ref}}(t_k) = \begin{pmatrix} 0 \\ -\sin(\Omega_0 t_k) \\ \cos(\Omega_0 t_k) \end{pmatrix}$$
- **Why it is here:** Feedback needs a target. In a quantum processor, this represents a clean local oscillator clock with zero noise.
- **Parameters & Feasibility:**
  - `Omega0 = 2*pi*3e6` rad/s `[PAPER]`: 3 MHz Rabi frequency (one full rotation takes $T_{\text{Rabi}} = 333.3\text{ ns}$).
  - `Ts = 5e-9` s `[CHOICE]`: **Why 5 ns?** One Rabi cycle is $333.3\text{ ns}$, so $T_s = 5\text{ ns}$ gives $333.3 / 5 \approx 66.7$ samples per rotation—plenty fine to track the oscillation smoothly without aliasing. Also, the fastest filter pole is $f_c = 10\text{ MHz}$ (time constant $\tau_{\text{LPF}} = 1/(2\pi f_c) \approx 15.9\text{ ns}$), so $T_s = 5\text{ ns}$ is more than $3\times$ faster than the LPF dynamics, and divides $\tau = 250\text{ ns}$ into an exact integer $N = 50$ steps. (Verified in Test `T7`: halving $T_s$ to $2.5\text{ ns}$ changes $D$ by $< 0.0052$.)
- **Delivered to next stage:** $\theta_{\text{ref}}(t_k)$ goes to the Phase Error block (Stage 6) and Metrics.

**Stage 0 Output & Simulink Block (`Reference`):**
- **Test `T1` (Noise-free rotation, `80 us`):** `max_err = 2.383e-13` (tolerance `1.000e-09`) — **PASS**

![Reference Subsystem](figures/slx_Reference.png)

---

### Stage 1: The Microwave Actuator (Amplitude Modulation + Bandwidth Limit)
- **Files:** [simulate.m](simulate.m) (lines 121–123), Simulink `Actuator` subsystem in [build_model.m](build_model.m)
- **What is happening:** The controller asks for a frequency nudge $u_k$ (in rad/s). Before that nudge reaches the qubit, real hardware does two things:
  1. **Saturation:** Clips $u_k$ to $[-u_{\max}, +u_{\max}]$.
  2. **Low-Pass Filtering (LPF):** Smooths sharp jumps in $u_k$ through a first-order filter so the microwave envelope $a_k$ cannot change instantaneously.
- **Why it is here:** Real microwave mixers, cables, and IQ modulators have finite bandwidth ($f_c = 10\text{ MHz}$) and finite power limits. Without modelling this lag, a controller would think its commands act instantly and would oscillate violently.
- **Governing Equations:**
  $$\alpha = e^{-2\pi f_c T_s}, \qquad a_{k+1} = \alpha\, a_k + (1 - \alpha)\,\text{sat}(u_k), \qquad a_0 = 0$$
  $$\Omega_k = (1 + \epsilon)(\Omega_0 + a_k)$$
  *(In Simulink, this is the discrete transfer function $\frac{1-\alpha}{z-\alpha}$, which has zero direct feedthrough—meaning no algebraic loop.)*
- **Parameters & Feasibility:**
  - `fc = 10e6` Hz `[PAPER]`: Hardware LPF cutoff from the 2012 experiment ($\alpha \approx 0.7304$).
  - `LPF order = 1` `[CHOICE]`: The paper states the 10 MHz bandwidth but not the filter order; first-order is the simplest causal physical RC/RL model and matches a single discrete state $a_k$.
  - `u_max = 0.2 * Omega0` (`2*pi*0.6e6` rad/s) `[CHOICE]`: **Why 20%?** We only need small frequency nudges ($\pm 0.6\text{ MHz}$) to steer phase against noise of rate $\Gamma_2 \approx 2\pi \times 0.154\text{ MHz}$ (about $4\times$ larger than $\Gamma_2$, so it has enough authority without distorting the rotating-wave approximation or driving unwanted transitions).
  - `eps = 0` nominal `[CHOICE]`: Fractional gain calibration error between what the controller thinks the microwave power is and what the qubit actually feels (swept $\pm 10\%$ in `E3`/`E8`).
- **Delivered to next stage:** The actual Rabi drive frequency $\Omega_k = (1+\epsilon)(\Omega_0 + a_k)$ enters the Quantum Plant (Stage 2).

**Stage 1 Outputs, Simulink Block (`Actuator`), & Control Signal Plot:**
- **Control Effort `Ju` (Nominal `E1`, `M = 500`):**
  - Open Loop: `Ju = 0.000e+00 +/- 0.000e+00`
  - Controller A (PLL): `Ju = 8.301e+08 +/- 2.410e+05`
  - Controller B (LQI): `Ju = 5.891e+08 +/- 2.117e+06` *(uses ~29% less control energy than PLL while achieving higher synchronization)*

![Actuator Subsystem](figures/slx_Actuator.png)

![Example Control Command u(t)](figures/fig5_command_u.png)

---

### Stage 2: The Quantum Plant (The Driven Qubit Under Measurement)
- **Files:** [step_cond.m](step_cond.m), [simulate.m](simulate.m), Simulink `Plant` subsystem in [build_model.m](build_model.m)
- **What is happening:** The microwave pulse $\Omega_k$ hits the superconducting qubit. Its state is a 3D arrow inside a unit ball called the **Bloch vector** $\vec{r}_k = (x_k, y_k, z_k)^T$, starting at the North Pole $\vec{r}_0 = (0, 0, 1)^T$ (ground state $|0\rangle$).
  In every 5 ns step, three physical things happen at once:
  1. **Coherent Rotation:** The microwave drive rotates $\vec{r}_k$ around the $x$-axis by angle $\Omega_k T_s$ (and detuning $\Delta\omega$ rotates around $z$).
  2. **Decoherence (Shrinking the Arrow):** Energy relaxation ($T_1$) pulls $z$ back toward $+1$, while unmonitored dephasing ($\gamma_u$) and imperfect measurement shrink $x$ and $y$.
  3. **Quantum Back-Action (Random Kick):** Because we are continuously measuring $z_k$, the random photon/voltage outcome $dy_k$ gives the qubit's state a real physical kick (the quantum trajectory)!
- **Why it is here:** This is the physical system we are controlling. Importantly, we use the **exact** rotation $U = \exp(-i H T_s)$ followed by the positivity-preserving **Rouchon–Ralph** Kraus update so the density matrix $\rho$ never develops negative probabilities or drifts off the Bloch sphere (verified in `T1`–`T4`).
- **Governing Equations:**
  $$H = \frac{\Omega_k}{2}\sigma_x + \frac{\Delta\omega}{2}\sigma_z, \qquad U = \cos\!\left(\frac{w T_s}{2}\right)I - i\sin\!\left(\frac{w T_s}{2}\right)\frac{\Omega_k \sigma_x + \Delta\omega \sigma_z}{w}, \quad w = \sqrt{\Omega_k^2 + \Delta\omega^2}$$
  $$\rho_r = U \rho_k U^\dagger, \qquad M_k = I - \frac{1}{2}A T_s + \sqrt{\eta}\,c\,dy_k + \frac{\eta}{2}c^2(dy_k^2 - T_s)$$
  $$\rho_{k+1} = \frac{M_k \rho_r M_k^\dagger + \left[(1-\eta)c\rho_r c^\dagger + L_u\rho_r L_u^\dagger + L_1\rho_r L_1^\dagger\right]T_s}{\text{Tr}(\cdots)}$$
  where $c = \sqrt{\Gamma_\phi/2}\,\sigma_z$, $L_u = \sqrt{\gamma_u/2}\,\sigma_z$, $L_1 = \sqrt{\Gamma_1}\,\sigma_-$, and $A = c^\dagger c + L_u^\dagger L_u + L_1^\dagger L_1$.
- **Parameters & Feasibility:**
  - `T1 = 20e-6` s `[PAPER]` $\implies$ `Gamma1 = 5.0e4` 1/s `[DERIVED]`: Excited-state lifetime.
  - `Gphi = 2*pi*0.134e6` 1/s `[PAPER]`: Measurement-induced dephasing rate (how strongly the readout probes $z$).
  - `Genv = 2*pi*0.020e6` 1/s `[PAPER]` $\implies$ `gu = Genv - Gamma1/2` `[DERIVED]`: Environmental pure dephasing.
  - `Gamma2 = Gamma1/2 + gu + Gphi = 2*pi*0.154e6` 1/s `[DERIVED]`: Total transverse decay rate.
  - `eta = 0.46` (`eta_det`) `[PAPER]`: Detector efficiency. *(Crucial physics note: the paper's $\eta_{\text{tot}} = 0.40$ already lumps in environmental dephasing; since we model $\gamma_u$ explicitly, we must use $\eta_{\text{det}} = 0.46$ so we don't double-count environmental dephasing.)*
- **Delivered to next stage:** The qubit's $z$-projection $z_k$ is probed by the Readout Channel (Stage 3).

**Stage 2 Outputs, Simulink Block (`Plant`), & Trajectory Plots:**
- **Test `T2` (Vectorized Bloch vs 2x2 matrix):** `max_diff = 5.551e-16` (tol `1.000e-12`) — **PASS**
- **Test `T3` (Physicality over 80 us):** `|tr-1| = 0.000e+00`, `herm = 0.000e+00`, `min_eig = 1.079e-05` — **PASS**
- **Test `T4` (Ensemble `M_t = 2000` vs exact `expm`):** `max_diff = 0.0418`, `max(diff/tol) = 0.8433` (`<= 1`) — **PASS**

![Plant Subsystem](figures/slx_Plant.png)

![Example Trajectory z(t) vs Reference](figures/fig1_example_trajectory.png)

![Ensemble Mean z(t)](figures/fig2_ensemble_mean_z.png)

---

### Stage 3: The Continuous Readout & Noise Channel
- **Files:** [make_noise.m](make_noise.m), [simulate.m](simulate.m) (line 61), Simulink `Readout` subsystem in [build_model.m](build_model.m)
- **What is happening:** A weak microwave readout tone bounces off the qubit cavity and carries a tiny voltage proportional to $z_k$, buried under huge quantum/amplifier white noise $dW_k$.
- **Why it is here:** In quantum mechanics, you cannot read $z_k$ cleanly without instantly collapsing the qubit. A *weak* continuous measurement lets the qubit keep oscillating while dripping out noisy clues $dy_k$.
- **Governing Equation:**
  $$dy_k = \sqrt{2\eta\,\Gamma_\phi}\,z_k\,T_s + dW_k, \qquad dW_k \sim \mathcal{N}(0, T_s)$$
  *(Notice the signal amplitude per sample is $\sqrt{2\eta\Gamma_\phi}\,T_s \approx 880.1 \times 5\times 10^{-9} \approx 4.40\times 10^{-6}$, while the noise standard deviation is $\sqrt{T_s} \approx 7.07\times 10^{-5}$—so the noise is about **$16\times$** the signal per 5 ns sample, requiring integration/filtering over many samples.)*
- **Parameters & Feasibility:**
  - `seed_eval = 1001`, `seed_tune = 2002` `[CHOICE]`: Separate seeds so tuning never overfits to the evaluation noise realizations; `Threefry` substreams guarantee `parfor`-invariance (verified in `T8`).
- **Delivered to next stage:** The noisy measurement increment $dy_k$ enters the Loop Delay (Stage 4)—and *simultaneously* updates the Plant's own state in Stage 2 (because back-action and the measurement record share the exact same $dW_k$).

**Stage 3 Output & Simulink Block (`Readout`):**
- **Test `T8` (Reproducibility `for` vs `parfor`):** `noise_diff = 0.0e+00`, `sim_diff = 0.0e+00` — **PASS**

![Readout Subsystem](figures/slx_Readout.png)

---

### Stage 4: The Loop Delay (Cables, Amplifiers, FPGA Latency)
- **Files:** [simulate.m](simulate.m) (lines 65–66), Simulink `LoopDelay` subsystem in [build_model.m](build_model.m)
- **What is happening:** The signal $dy_k$ travels out of the dilution refrigerator through coax cables, amplifiers, ADCs, and FPGA logic. It arrives at the controller $\tau = 250\text{ ns}$ late.
- **Why it is here:** In real superconducting-qubit experiments, round-trip latency is hundreds of nanoseconds. At $\Omega_0 = 3\text{ MHz}$, $250\text{ ns}$ is $270^\circ$ of phase rotation!
- **Governing Equations (Exact Indexing):**
  At step $k$, the newest sample available to the controller is from $N+1$ steps earlier:
  $$j_t = k - N_{\text{true}} - 1, \qquad j_b = k - N_{\text{nom}} - 1, \qquad N = \text{round}(\tau / T_s) = 50$$
  *(Why $N+1$? Because $dy_{k-N-1}$ represents the measurement integrated over $[t_{k-N-1}, t_{k-N}]$, which finishes at $t_{k-N} = t_k - \tau$.)*
- **Parameters & Feasibility:**
  - `tau = 250e-9` s `[PAPER]` $\implies$ `N = 50` `[DERIVED]`: Measured total loop delay from Vijay et al. (2012).
- **Delivered to next stage:** Delayed sample $dy_{j_t}$ goes to Controller A (Stage 7A) or Controller B's Quantum Filter (Stage 5a).

**Stage 4 Output, Simulink Block (`LoopDelay`), & Delay Sweep (`E5`):**
```text
--- E5: True delay tau (controller keeps 250 ns) ---
  tau=200 ns: D_A=0.1691, D_B=0.3273
  tau=225 ns: D_A=0.2963, D_B=0.5006
  tau=250 ns: D_A=0.3552, D_B=0.5602
  tau=275 ns: D_A=0.3362, D_B=0.4951
  tau=300 ns: D_A=0.2445, D_B=0.3246
```

![LoopDelay Subsystem](figures/slx_LoopDelay.png)

![E5: Loop Delay Robustness](figures/fig7c_E5_tau.png)

---

### Stage 5 (Controller B Only): Quantum Filter + Delay Predictor
This is the "brain" of Controller B, split into two sub-stages:

#### Stage 5a: Quantum Filter (Reconstructing the Past)
- **Files:** [step_cond.m](step_cond.m), [step_det.m](step_det.m), [simulate.m](simulate.m) (lines 78–86), Simulink `Filter` subsystem in [build_model.m](build_model.m)
- **What is happening:** As each delayed measurement $dy_{j_t}$ arrives (from time $j_b = k - N_{\text{nom}} - 1$), the filter runs a **digital twin** of the qubit using the nominal parameters `P_nom` (with `eps = 0` hardcoded in `Omega0 + a_hat` per specification) and the past command $u_{j_b}$ from the Command Buffer, advancing its state estimate $\hat{\rho}$ from $j_b$ to $j_b+1 = k - N_{\text{nom}}$.
- **Why it is here:** Instead of treating $dy$ as a simple classical sine wave, the filter uses the exact quantum Bayes rule (`step_cond`) to track both the qubit's phase *and* its purity/amplitude. Under nominal conditions (`P_nom == P_true`), `F_est = 1.0000` serves as a **correctness/consistency check** confirming that the filter's state matches the plant identically—not a performance result.

#### Stage 5b: Delay Predictor (Fast-Forwarding to the Present)
- **Files:** [step_det.m](step_det.m), [simulate.m](simulate.m) (lines 89–98), Simulink `Predictor` & `CommandBuffer` subsystems in [build_model.m](build_model.m)
- **What is happening:** $\hat{\rho}$ is still 250 ns in the past! We haven't seen the measurements from the last 50 steps yet, *but we DO know the last 50 commands $u_{k-50}, \dots, u_{k-1}$ we sent!* So the predictor copies $(\hat{\rho}, \hat{a})$ into $(p, a_p)$ and rolls them forward $\min(k, N_{\text{nom}})$ steps using `step_det` (the expected/average quantum evolution without a measurement record).
- **Why it is here:** To cancel the 250 ns delay. **Proof it is essential:** In ablation `E2`, turning off the predictor causes Controller B to collapse from $D = 0.5602$ down to $D = -0.0086$ (no better than open loop!). With the predictor on, predicted state fidelity reaches $F_{\text{pred}} = 0.9667$.
- **Delivered to next stage:** The present-time predicted Bloch vector $p_k$ and predicted actuator state $a_p$ go to Stage 6.

**Stage 5 Outputs, Simulink Blocks (`Filter`, `CommandBuffer`, `Predictor`), & Fidelity Plot:**
- **Test `T5` (Estimator identity):** `max_err = 0.000e+00` (tol `1.000e-10`) — **PASS**
- **Nominal `E1` Fidelities (`M = 500`):** `F_est = 1.0000 +/- 0.0000`, `F_pred = 0.9667 +/- 0.0001`
- **Ablation `E2` (B without predictor):** `D = -0.0086 +/- 0.0017`, `F_pred = 0.7496 +/- 0.0015`

![Filter Subsystem](figures/slx_Filter.png)

![CommandBuffer Subsystem](figures/slx_CommandBuffer.png)

![Predictor Subsystem](figures/slx_Predictor.png)

![Estimator and Predictor Fidelity](figures/fig6_F_est_pred.png)

---

### Stage 6: Phase Error Extraction
- **Files:** [simulate.m](simulate.m) (lines 101–103), Simulink `PhaseError` subsystem in [build_model.m](build_model.m)
- **What is happening:** Extracts the qubit's predicted angle $\theta_p = \text{atan2}(-p_y, p_z)$ and subtracts the metronome angle $\theta_{\text{ref}} = \Omega_0 t_k$, wrapping the result cleanly into $[-\pi, \pi]$:
  $$e_k = \text{atan2}(\sin(\theta_p - \Omega_0 t_k), \cos(\theta_p - \Omega_0 t_k))$$
- **Why it is here:** Converts a 3D quantum state into a single signed angle error (in radians) so a linear feedback controller can steer it to zero.
- **Delivered to next stage:** Phase error $e_k$ goes to the LQI Controller (Stage 7B).

**Stage 6 Outputs, Simulink Block (`PhaseError`), & Phase Error Histogram:**
- **RMS Phase Error `e_rms` (Nominal `E1`, `M = 500`):**
  - Open Loop: `e_rms = 1.8203 +/- 0.0156 rad`
  - Controller A (PLL): `e_rms = 1.2245 +/- 0.0160 rad`
  - Controller B (LQI): `e_rms = 0.7432 +/- 0.0079 rad`

![PhaseError Subsystem](figures/slx_PhaseError.png)

![Phase Error Distribution](figures/fig4_e_histogram.png)

---

### Stage 7: The Feedback Controllers (A vs. B)

#### Option 7A: Baseline PLL (Controller A)
- **Files:** [simulate.m](simulate.m) (lines 68–75), [tune.m](tune.m), Simulink `PLL` subsystem in [build_model.m](build_model.m)
- **What is happening:** Filters the delayed readout $dy_{j_t}/T_s$ with a 10 MHz record LPF ($I_k$), multiplies by a phase-shifted reference sine wave $\sin(\Omega_0 j_b T_s - \text{lag})$ (demodulation), scales by gain $F$, and clips to $\pm u_{\max}$:
  $$I_k = \alpha I_{k-1} + (1-\alpha)\frac{dy_{j_t}}{T_s}, \qquad u_k = \text{sat}\!\left(F\,\Omega_0\,\frac{2}{k_M |H_0|}\,I_k \sin(\Omega_0 j_b T_s - \text{lag})\right)$$
  where $H_0 = \frac{1-\alpha}{1-\alpha e^{-i\Omega_0 T_s}}$ compensates the LPF's gain and phase lag at $\Omega_0$.
- **Parameters & Feasibility:**
  - `F0 = sqrt(eta_tot)*Gamma2/Omega0 = 0.03247` `[PAPER]`: Analytic gain ignoring delay/LPF.
- Tuned over `F0 * [0.25 0.5 0.75 1 1.5 2 3 4]` `[CHOICE]` $\implies$ `F_best = 4 * F0 = 0.129864` (`D = 0.3552` on eval).

**Stage 7A Outputs & Simulink Block (`PLL`):**
```text
--- Controller A (PLL) Tuning (M_tune = 100, seed = 2002) ---
  mult=0.25 (F=0.00812): D = 0.2203 +/- 0.0182
  mult=0.50 (F=0.01623): D = 0.3117 +/- 0.0167
  mult=0.75 (F=0.02435): D = 0.3378 +/- 0.0161
  mult=1.00 (F=0.03247): D = 0.3479 +/- 0.0158
  mult=1.50 (F=0.04870): D = 0.3552 +/- 0.0155
  mult=2.00 (F=0.06493): D = 0.3576 +/- 0.0154
  mult=3.00 (F=0.09740): D = 0.3590 +/- 0.0154
  mult=4.00 (F=0.12986): D = 0.3591 +/- 0.0153
Best PLL: mult=4.00, F_best=0.129864, D=0.3591 +/- 0.0153
[T9-pll] max|dz|=1.697e-13, max|du/u_max|=5.203e-12 (tol 1.000e-09) -> PASS
```

![PLL Subsystem](figures/slx_PLL.png)

#### Option 7B: Discrete LQI with Conditional Anti-Windup (Controller B)
- **Files:** [design_lqi.m](design_lqi.m), [simulate.m](simulate.m) (lines 106–113), Simulink `LQI` subsystem in [build_model.m](build_model.m)
- **What is happening:** Uses an **engineering rotating-frame model** ($e' = a$, $a' = 2\pi f_c(u - a)$, $q' = e$, treating back-action and relaxation as disturbances—not a full SME linearization):
  $$A_d = \begin{pmatrix} 1 & T_s & 0 \\ 0 & \alpha & 0 \\ T_s & 0 & 1 \end{pmatrix}, \quad B_d = \begin{pmatrix} 0 \\ 1-\alpha \\ 0 \end{pmatrix}, \quad Q_w = \text{diag}\!\left(\frac{1}{e_{\max}^2},\, \frac{1}{u_{\max}^2},\, \frac{1}{(e_{\max} T_i)^2}\right), \quad R_w = \frac{\rho_R}{u_{\max}^2}$$
  Computes optimal discrete gains $K_g = \text{dlqr}(A_d, B_d, Q_w, R_w)$, then forms:
  $$\text{raw} = -(K_{g,1} e_k + K_{g,2} a_p + K_{g,3} q_k), \qquad u_k = \text{sat}(\text{raw})$$
  with **conditional anti-windup**: $q_{k+1} = q_k + T_s e_k$ **only if** $|\text{raw}| \le u_{\max}$ OR $\text{raw}\cdot(-K_{g,3} e_k) < 0$ (preventing the integrator from winding up when saturated).
- **Parameters & Feasibility:**
  - `e_max = 0.2` rad `[CHOICE]`: ~11.5° phase error scale (well inside the linear $\sin(e)\approx e$ regime).
  - `Ti` grid `[0.5 1 2 5]*1e-6` s, `rho_R` grid `[0.1 0.3 1 3 10]` `[CHOICE]`: Bryson's rule normalization so states and control effort are weighted on comparable scales. (`sim.Ti = 1e-6` in `config.m` is the default fallback used by `T5`/`T8`/`run_T9` when `tuned.mat` is absent; tuning selected `rho_R = 0.10`, `Ti_best = 0.5 us` $\implies$ `Kg = [4.5525e7, 1.6999, 8.0488e13]`, closed-loop pole radius `0.989987 < 1`.)
- **Delivered to next stage:** The saturated microwave frequency command $u_k$ loops back to the Actuator (Stage 1) and Command Buffer, completing the loop!

**Stage 7B Outputs & Simulink Block (`LQI`):**
```text
Best LQI: rho_R=0.10, Ti=0.5us, D=0.5636
Kg_best = [4.552498e+07, 1.699903e+00, 8.048808e+13]
max(abs(eig(Ad - Bd*Kg))) = 0.989987 (< 1)
[T9-lqi] max|dz|=3.722e-13, max|du/u_max|=2.741e-11 (tol 1.000e-09) -> PASS
```
- **Ablation `E2` (B without integrator):** `D = 0.5601 +/- 0.0033`

![LQI Subsystem](figures/slx_LQI.png)

---

### Stage 8: Evaluation & Metrics
- **Files:** [metrics.m](metrics.m), [run_experiments.m](run_experiments.m), [make_figures.m](make_figures.m)
- **What is happening:** Discards the initial `t_skip = 10 us` `[CHOICE]` transient (so metrics measure steady-state lock, not the initial turn-on from $|0\rangle$) and averages over `M = 500` `[CHOICE]` independent runs (`T = 80 us` `[PAPER]`):
  - **Synchronization efficiency:** $D = \langle \vec{r}_{\text{ref}} \cdot \vec{r}_{\text{true}} \rangle$ (nominal: $D_A = 0.3552 \pm 0.0079$, $D_B = 0.5602 \pm 0.0033$, paired gain $\Delta D = +0.2049 \pm 0.0053$).
  - **Note on `E4` (Detuning):** The flat `E4` curve ($\Delta\omega/2\pi = \pm 0.2\text{ MHz}$) is **weak evidence of detuning robustness**, because $\sqrt{3^2 + 0.2^2}\text{ MHz} \approx 3.0067\text{ MHz}$ changes the $3\text{ MHz}$ rotation rate by only $\sim 6.7\text{ kHz}$ ($0.22\%$).
  - **Delay and drift limits:**
    - *Delay limit (`E5`):* Performance peaks at matched $\tau = 250\text{ ns}$ ($D_B = 0.5602$) and degrades symmetrically under unmodelled delay mismatch: $\pm 25\text{ ns}$ reduces $D_B$ to $0.5006 / 0.4951$, and $\pm 50\text{ ns}$ reduces $D_B$ to $0.3273 / 0.3246$.
    - *Drift / gain-mismatch limit (`E3`, `E8`):* Without calibration, Rabi-frequency drift or gain mismatch of $\pm 5\%$ to $\pm 10\%$ collapses $D_B$ ($0.1801 / 0.2218$ at $\pm 5\%$; $-0.0897 / -0.0635$ at $\pm 10\%$) because the filter and predictor assume $\epsilon = 0$ and accumulate phase error over the $250\text{ ns}$ roll-forward. See **Stage 9** for how pre-run open-loop calibration (`calibrate_eps.m`) eliminates static $\epsilon$ mismatch and restores $D_B = 0.5596\text{–}0.5602$.

**E9: Control-Law Comparison (Identical Filter, Predictor, Noise, and Seed `1001`, `M = 500`):**

| Control Law | $D$ (95% CI) | $J_u$ ($\text{rad}^2/\text{s}$) | Saturation Fraction |
| :--- | :---: | :---: | :---: |
| **LQI** (`Kg_best`) | `0.5602 +/- 0.0033` | `5.891e+08 +/- 2.117e+06` | `45.69% +/- 0.27%` |
| **P only** (`[Kg_best(1), 0, 0]`) | `0.5605 +/- 0.0034` | `7.305e+08 +/- 1.512e+06` | `62.47% +/- 0.21%` |
| **Bang-bang** (`-u_max*sign(e)`) | `0.5605 +/- 0.0033` | `9.949e+08 +/- 1.569e-07` | `100.00% +/- 0.00%` |

- **What E9 shows:** All three control laws achieve virtually identical synchronization ($D \approx 0.5602\text{–}0.5605$, within CI). Thus, the **`+0.205` synchronization gain over PLL (`0.3552 -> 0.5602`) comes from the quantum filter + delay predictor**, not from the LQI feedback law. LQI's advantage is **control efficiency**: it uses **19% less control energy** than P-only (`5.891e8` vs `7.305e8`) and **41% less** than bang-bang (`9.949e8`), with **45.69% saturation** vs **62.47%** and **100.00%**.

**Stage 8 Outputs, Robustness Sweeps, & Summary Table:**
```text
--- T6 & T7 Verification ---
[T6] Sign check: D_open=-0.0051, D_A=0.3479 (+0.3531), D_B=0.5621 (+0.5673) -> PASS
[T7] Time-step Ts vs Ts/2: |dD_A|=0.00510, |dD_B|=0.00158 (tol 0.010) -> PASS
```

**E1 & E2 Summary Table (`M = 500`, `seed = 1001`, 95% CI; Paired `(B - A)` $\Delta D = 0.2049 \pm 0.0053$):**

| Controller | $D$ | $F_{\text{target}}$ | $e_{\text{rms}}$ (rad) | $r_{yz}$ | $J_u$ ($\text{rad}^2/\text{s}$) | $F_{\text{est}}$ | $F_{\text{pred}}$ |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| Open Loop | `-0.0104 +/- 0.0102` | `0.4948 +/- 0.0051` | `1.8203 +/- 0.0156` | `0.6752 +/- 0.0023` | `0.000e+00 +/- 0.000e+00` | N/A | N/A |
| A (PLL) | `0.3552 +/- 0.0079` | `0.6776 +/- 0.0040` | `1.2245 +/- 0.0160` | `0.6755 +/- 0.0024` | `8.301e+08 +/- 2.410e+05` | N/A | N/A |
| B (LQI Full) | `0.5602 +/- 0.0033` | `0.7801 +/- 0.0017` | `0.7432 +/- 0.0079` | `0.6751 +/- 0.0023` | `5.891e+08 +/- 2.117e+06` | `1.0000 +/- 0.0000` | `0.9667 +/- 0.0001` |
| B (No Predictor) | `-0.0086 +/- 0.0017` | `0.4957 +/- 0.0008` | `1.7495 +/- 0.0033` | `0.6761 +/- 0.0024` | `9.417e+08 +/- 4.127e+05` | `1.0000 +/- 0.0000` | `0.7496 +/- 0.0015` |
| B (No Integrator) | `0.5601 +/- 0.0033` | `0.7801 +/- 0.0017` | `0.7427 +/- 0.0078` | `0.6751 +/- 0.0023` | `5.508e+08 +/- 2.261e+06` | `1.0000 +/- 0.0000` | `0.9667 +/- 0.0001` |

![Synchronization Efficiency D(t)](figures/fig3_D_of_t.png)

![E3: Gain Mismatch Robustness](figures/fig7a_E3_eps.png)

![E4: Detuning Robustness](figures/fig7b_E4_dw.png)

![E6: Matched Efficiency Sweep](figures/fig7d_E6_eta.png)

![E7: Relaxation Time T1 Robustness](figures/fig7e_E7_T1.png)

![E8: 2D Robustness Heatmaps](figures/fig8_E8_heatmaps.png)

---

### Stage 9: Pre-Run Gain Calibration (`calibrate_eps.m`) & Calibrated `E3`/`E8`
- **Files:** [calibrate_eps.m](calibrate_eps.m), [run_T10.m](tests/run_T10.m), [run_calibrated_experiments.m](run_calibrated_experiments.m), [make_calibrated_figures.m](make_calibrated_figures.m)
- **Why it is here:** In `E3` and `E8`, uncalibrated plant gain mismatch ($\epsilon = \pm 5\%, \pm 10\%$) caused both controllers to collapse because the filter/predictor assumed $\epsilon = 0$. Before closing the loop, a brief open-loop calibration can measure the true $\epsilon$ directly from the qubit's Rabi oscillation frequency.
- **What is happening & Governing Equations:**
  1. Run `M_cal = 100` `[CHOICE]` open-loop shots ($u = 0$, $80\ \mu\text{s}$) with dedicated seed `3003` `[CHOICE]`.
  2. Run a bank of `step_cond` quantum filters across candidate gains $\epsilon_c \in [-0.12 : 0.02 : 0.12]$ `[CHOICE]` and compute the continuous-measurement log-likelihood over all steps and shots:
     $$\mathcal{L}(\epsilon_c) = \sum_{\text{shots}} \sum_{k=0}^{K-1} \left( h_k\, dy_k - \frac{1}{2} h_k^2 T_s \right), \qquad h_k = k_M \hat{z}_k \quad (\text{before update})$$
  3. Fit a 3-point parabola around the peak of $\mathcal{L}(\epsilon_c)$ to obtain $\hat{\epsilon}$.
  4. Divide the microwave drive by $(1 + \hat{\epsilon})$ for both Controllers A and B, leaving effective plant mismatch $\epsilon_{\text{eff}} = \frac{1 + \epsilon}{1 + \hat{\epsilon}} - 1$. *(Note: calibration is applied as $\epsilon_{\text{eff}}$ in the MATLAB simulation scripts only; the Simulink model `qubit_loop.slx` was not modified.)*
- **Outputs (`T10` & Calibrated `E3`/`E8`, saved separately to `results/E3_E8_cal.mat`):**
  ```text
  === T10: Calibration Accuracy (tol = 0.0050) ===
    eps_true=-0.1000 -> eps_hat=-0.09899, |err|=0.00101 -> PASS
    eps_true=-0.0500 -> eps_hat=-0.05046, |err|=0.00046 -> PASS
    eps_true=+0.0000 -> eps_hat=+0.00061, |err|=0.00061 -> PASS
    eps_true=+0.0500 -> eps_hat=+0.05101, |err|=0.00101 -> PASS
    eps_true=+0.1000 -> eps_hat=+0.09899, |err|=0.00101 -> PASS

  === Calibrated E3 (M = 500, seed = 1001) ===
    eps=-0.10 -> eps_hat=-0.09899, eps_eff=-0.00112 | D_A=0.3517, D_B=0.5596
    eps=-0.05 -> eps_hat=-0.05046, eps_eff=+0.00048 | D_A=0.3564, D_B=0.5602
    eps=+0.00 -> eps_hat=+0.00061, eps_eff=-0.00061 | D_A=0.3534, D_B=0.5600
    eps=+0.05 -> eps_hat=+0.05101, eps_eff=-0.00096 | D_A=0.3523, D_B=0.5598
    eps=+0.10 -> eps_hat=+0.09899, eps_eff=+0.00092 | D_A=0.3574, D_B=0.5602
  ```
  Across the full 2D `E8` grid ($\epsilon \in [-10\%, +10\%]$, $\Delta\omega/2\pi \in [-0.2, +0.2]\text{ MHz}$), calibration flattens `D_A` to `0.3479–0.3574` and `D_B` to `0.5565–0.5602`.

![E3: Uncalibrated vs Calibrated](figures/fig10_E3_calibrated.png)

![E8: Uncalibrated vs Calibrated Heatmaps](figures/fig11_E8_calibrated.png)
