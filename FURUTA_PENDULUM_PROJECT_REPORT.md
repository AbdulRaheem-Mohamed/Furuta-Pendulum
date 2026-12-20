# Furuta Rotary Inverted Pendulum: Modeling, Hardware Realization, Control Design, Performance Analysis & Digital Twin

**Platform:** Arduino Mega 2560 (`COM10`) · MATLAB / Simulink R2025b (Arduino Hardware Packages & Simscape Multibody)  
**Sampling Frequency:** `200 Hz` ($T_s = 0.005\text{ s}$)  
**Controllers Implemented & Hardware-Verified:** Energy-Based Swing-Up + **Discrete LQR**, **Discrete Pole Placement (PP)**, and **Cascaded PID**

---

## 1. Executive Summary

This report documents the complete design, mathematical modeling, hardware realization, supervisory Stateflow architecture, controller synthesis, quantitative performance comparison, and 3D Digital Twin dashboard for a **Furuta (Rotary) Inverted Pendulum**.

The system was developed and validated in two tightly coupled stages:
1. **Physics-Based Digital Validation:** A 3D Simscape Multibody model (`hybridAssembly.slx`) parameterized with the project body and joint-damping constants, used to synthesize and benchmark all three balancing controllers.
2. **Real-Time Embedded Hardware Deployment:** A `200 Hz` Simulink Embedded Coder model (`furuta_mega2560.slx`) targeting the **Arduino Mega 2560**, augmented with a custom direct-port AVR quadrature encoder driver (`hwq_encoder.h/.cpp`), external `4.7 kΩ` pull-up conditioning, and a standalone `115200` baud serial telemetry/command link (`hw_serial_link.h/.cpp`) driving a live MATLAB **3D Digital Twin & Control Dashboard** (`furuta_dashboard.m`) without requiring Simulink Monitor & Tune.

All four operating modes — **Right/Left Swing-Up**, **LQR**, **Pole Placement (PP)**, and **Cascaded PID** — were verified to swing up, capture, and stably balance the physical pendulum upright with zero missed encoder edges (`hwq_missed = 0`).

---

## 2. Mathematical Modeling & Linearization

### 2.1 Coordinate System & State Vector

The Furuta pendulum consists of a horizontal rotary arm of length $L_0$ driven by a DC gearmotor (angle $\theta_0$), carrying a freely pivoted vertical pendulum of center-of-mass distance $l_1$ and mass $m_1$ (angle $\theta_1$):

- **Hanging-down equilibrium:** $\theta_1 = 0\text{ rad}$
- **Upright unstable equilibrium:** $\theta_1 = \pm\pi\text{ rad}$
- **Wrapped upright angular error:**

$$\alpha = \operatorname{mod}(\theta_1, 2\pi) - \pi \in [-\pi, \pi), \qquad \alpha = 0 \text{ at upright}$$

The 4-element state vector around the upright equilibrium is defined as:

$$x = \begin{bmatrix} \theta_0 - \theta_{0,\text{ref}} \\ \dot{\theta}_0 \\ \alpha \\ \dot{\theta}_1 \end{bmatrix}, \qquad u = \tau_{\text{arm}}\;[\text{N}\cdot\text{m}]$$

### 2.2 Nonlinear Equations of Motion (Euler–Lagrange)

With generalized coordinates $q = [\theta_0,\; \theta_1]^T$, the kinetic energy $T$ and gravitational potential energy $V$ are:

$$T = \frac{1}{2}\left(J_0 + m_1 L_0^2 + J_1 \sin^2\theta_1\right)\dot{\theta}_0^2 - m_1 L_0 l_1 \cos\theta_1\,\dot{\theta}_0\dot{\theta}_1 + \frac{1}{2}J_1 \dot{\theta}_1^2$$

$$V = m_1 g l_1 (1 - \cos\theta_1)$$

Applying the Euler–Lagrange equations with viscous joint damping $(b_0, b_1)$ yields:

$$M(\theta_1)\ddot{q} + C(q, \dot{q})\dot{q} + D\dot{q} + g(q) = \begin{bmatrix} 1 \\ 0 \end{bmatrix} u$$

where the inertia matrix is:

$$M(\theta_1) = \begin{bmatrix} J_0 + m_1 L_0^2 + J_1 \sin^2\theta_1 & -m_1 L_0 l_1 \cos\theta_1 \\ -m_1 L_0 l_1 \cos\theta_1 & J_1 \end{bmatrix}$$

Notice the sign reversal of the off-diagonal coupling term $M_{12}(\theta_1) = -m_1 L_0 l_1 \cos\theta_1$:
- At **hanging down** ($\theta_1 = 0$, $\cos 0 = +1$): $M_{12} < 0 \implies +u$ accelerates the pendulum in the $+\theta_1$ direction.
- At **upright** ($\theta_1 = \pi$, $\cos\pi = -1$): $M_{12} > 0 \implies +u$ accelerates the pendulum in the $-\alpha$ direction, driving the arm *under* a positive lean ($\alpha > 0$) to restore balance.

### 2.3 Linearized Upright State-Space Model

Linearizing around $\alpha = 0$ ($\theta_1 = \pi$, $\sin\alpha \approx \alpha$, $\cos\alpha \approx 1$, $\dot{\theta}_0^2 \approx 0$):

$$M_{\text{up}}\begin{bmatrix}\ddot{\theta}_0 \\ \ddot{\alpha}\end{bmatrix} + D\begin{bmatrix}\dot{\theta}_0 \\ \dot{\alpha}\end{bmatrix} + G_{\text{up}}\begin{bmatrix}\theta_0 \\ \alpha\end{bmatrix} = \begin{bmatrix}1 \\ 0\end{bmatrix}u$$

with:

$$M_{\text{up}} = \begin{bmatrix} J_0 + m_1 L_0^2 & m_1 L_0 l_1 \\ m_1 L_0 l_1 & J_1 \end{bmatrix}, \quad D = \begin{bmatrix} b_0 & 0 \\ 0 & b_1 \end{bmatrix}, \quad G_{\text{up}} = \begin{bmatrix} 0 & 0 \\ 0 & -m_1 g l_1 \end{bmatrix}$$

This produces the continuous-time state-space matrices $(A, B)$:

$$\dot{x} = A x + B u, \qquad A = \begin{bmatrix} 0 & 1 & 0 & 0 \\ 0 & -(M_{\text{up}}^{-1}D)_{11} & -(M_{\text{up}}^{-1}G_{\text{up}})_{12} & -(M_{\text{up}}^{-1}D)_{12} \\ 0 & 0 & 0 & 1 \\ 0 & -(M_{\text{up}}^{-1}D)_{21} & -(M_{\text{up}}^{-1}G_{\text{up}})_{22} & -(M_{\text{up}}^{-1}D)_{22} \end{bmatrix}, \quad B = \begin{bmatrix} 0 \\ (M_{\text{up}}^{-1})_{11} \\ 0 \\ (M_{\text{up}}^{-1})_{21} \end{bmatrix}$$

For digital execution on the Arduino Mega 2560 at $T_s = 0.005\text{ s}$ ($200\text{ Hz}$), $(A, B)$ is discretized via Zero-Order Hold (`c2d`):

$$x[k+1] = A_d x[k] + B_d u[k]$$

---

## 3. Hardware Architecture, Parameters & Engineering Solutions

### 3.1 Physical & Electrical Parameters

All verified parameters are frozen in `furuta_verified_params.mat`, `verified_parameters.csv`, `pendulum_params.m`, and `pendulum_hw_params.m`.

| Category | Parameter | Symbol | Value | Notes |
|---|---|---|---|---|
| **Geometry** | Arm length (motor to pivot) | $L_0$ | `0.05 m` | PDF Section 5 |
| | Pendulum pivot to CoM | $l_1$ | `0.06 m` | PDF Section 5 |
| **Design Body** | Pendulum mass (PDF) | $m_1$ | `0.010 kg` | Used in linearized $(A, B)$ |
| | Arm inertia (PDF) | $J_0$ | `1.4e-5 kg·m²` | $m_0 L_0^2$ |
| | Pendulum inertia (PDF) | $J_1$ | `3.6e-5 kg·m²` | $m_1 l_1^2$ |
| | Arm / Pendulum damping | $b_0, b_1$ | `2.12e-4`, `4.464e-8 N·m·s/rad` | Applied in Simscape & $(A,B)$ |
| **Weighed Rig** | Measured pendulum assembly | $m_p$ | `0.01861 kg` (`18.61 g`) | Rod + coupling + cylinder |
| | Measured encoder + bracket | $m_e$ | `0.125 kg` (`125 g`) | Mounted at arm tip $L_0$ |
| **Actuator** | DC Gearmotor | $V, N$ | `12 V`, `34:1`, `250 RPM` | Rated `0.422 N·m`, Peak `0.736 N·m` |
| | Electrical constants | $R_m, K_t, K_e$ | `4.4 Ω`, `0.0165 N·m/A`, `0.0165 V·s/rad` | PDF Section 6 |
| **Encoders** | Arm motor encoder | `hw_arm_cpr` | `1496 CPR` (`374 PPR × 4`) | `0.241°/count`, `D2 / D3` |
| | Pendulum optical encoder | `hw_pend_cpr` | `2400 CPR` (`600 PPR × 4`) | `0.150°/count`, `D18 / D19`, NPN open-collector |
| **Control Loop** | Sample period / rate | $T_s$ | `0.005 s` (`200 Hz`) | Zero CPU starvation on Mega 2560 |
| | Velocity filter cutoff | $f_c$ | `25 Hz` | Backward-Euler filtered derivative |

### 3.2 Arduino Mega 2560 Pinout

| Subsystem | Signal | Mega 2560 Pin | Conditioning / Notes |
|---|---|---|---|
| **Arm Encoder** | Channel A / B | `D2` (`INT4`) / `D3` (`INT5`) | `INPUT_PULLUP`, `hw_arm_dir_sign = +1` |
| **Pendulum Encoder** | Channel A / B | `D18` (`INT3`) / `D19` (`INT2`) | **External `4.7 kΩ` pull-up to `5V` on each pin**, `hw_pend_dir_sign = +1` |
| **H-Bridge Driver** | `ENA / PWMA` | `D9` | Timer2 PWM (`0–255`) |
| | `IN1` / `IN2` | `D7` / `D8` | Direction outputs (`hw_motor_dir_sign = +1`) |
| **Power & Ground** | Motor supply | `12 V` to H-bridge | Pendulum encoder `GND` wired directly to Arduino `GND` |

### 3.3 Key Hardware Engineering Problems Solved

1. **600 PPR Open-Collector Encoder EMI & Interrupt Speed (`hwq_encoder.h/.cpp`):**
   - Simulink's built-in `MW_ArduinoEncoder` block configures pins as `INPUT` (no pull-up) and calls slow `digitalRead()` inside ISRs, causing floating inputs and severe PWM-induced EMI counts (`-228,800` spurious counts) on the `600 PPR` optical encoder.
   - **Solution:** Added external `4.7 kΩ` pull-ups on `D18`/`D19` and replaced the Simulink pendulum encoder block with a custom direct-port AVR ISR (`hwq_encoder.h/.cpp`) reading `PIND` (`PD3`/`PD2`) in **2 CPU cycles (`0.125 µs`)**, decoding via a 16-state quadrature lookup table, returning atomic 32-bit counts (`hwq_read`), and tracking illegal 2-bit jumps (`hwq_missed`). Hardware verification confirmed `0` missed edges (`Alpha = 0.021 rad` upright, `3.139 rad` hanging down).

2. **Discrete Filtered Velocity Estimation:**
   - Raw finite differences amplify single-tick quantization noise. Both $\dot{\theta}_0$ and $\dot{\theta}_1$ use a backward-Euler low-pass derivative at $T_s = 0.005\text{ s}$ with $f_c = 25\text{ Hz}$:

$$G_d(z) = \frac{\frac{a}{T_s}(1 - z^{-1})}{1 - (1 - a)z^{-1}}, \qquad a = \frac{2\pi f_c T_s}{1 + 2\pi f_c T_s} = 0.4399$$

3. **H-Bridge Deadzone & Torque-to-PWM Mapping:**
   - Bench testing (`test_hardware_matlab(true)`) measured static breakaway around `PWM ≈ 35–50 / 255`. To prevent discontinuous limit-cycle buzzing around zero while maintaining instant micro-corrections (`±0.8°` upright blind zone), `Torque_to_HBridge` maps torque $u$ to 8-bit PWM as:

$$\text{PWM}(u) = \begin{cases} 0 \text{ (coast, } \text{IN1}=\text{IN2}=0\text{)}, & |u| \le u_{\text{db}} \\ \operatorname{round}\!\left(\text{PWM}_{\text{dz}} + (255 - \text{PWM}_{\text{dz}})\min\!\left(\frac{|u|}{T_{\max}}, 1\right)\right), & |u| > u_{\text{db}} \end{cases}$$

   with verified hardware parameters $T_{\max} = 0.045\text{ N}\cdot\text{m}$, $\text{PWM}_{\text{dz}} = 32$, and $u_{\text{db}} = 0.0012\text{ N}\cdot\text{m}$.

4. **Standalone `COM10` Telemetry Link (`hw_serial_link.h/.cpp`):**
   - Guarded by `#if !defined(EXT_MODE)`, the Mega 2560 streams `20 Hz` CSV packets (`$F,th0,alpha,u,pwm,state,ctrl,missed`) at `115200` baud and accepts 1-byte ASCII commands (`R`/`S`/`L`/`P`/`I`) directly from `furuta_dashboard.m` when deployed via **Build, Deploy & Start**, while preserving full **Monitor & Tune** compatibility.

---

## 4. Energy-Based Swing-Up Controller

To bring the pendulum from the hanging position ($\theta_1 = 0$) into the upright capture zone ($|\alpha| < 0.55\text{ rad}$) without tangling the encoder cable, an **Åström–Furuta energy-pumping controller** with velocity hysteresis and arm-limit hysteresis (`wall_lock`) is implemented.

### 4.1 Energy Pumping Equations

The pendulum's mechanical energy relative to hanging down is:

$$E(\theta_1, \dot{\theta}_1) = \frac{1}{2} J_{\text{sw}} \dot{\theta}_1^2 + G_{\text{sw}}(1 - \cos\theta_1), \qquad E_{\text{ref}} = 2 G_{\text{sw}}$$

where $G_{\text{sw}} = m_p g l_1 = 0.018609 \times 9.81 \times 0.06 = 0.010953\text{ N}\cdot\text{m}$ uses the weighed pendulum mass, and $J_{\text{sw}} = 3.6 \times 10^{-5}\text{ kg}\cdot\text{m}^2$ prevents premature braking ($E > E_{\text{ref}}$) right before $180^\circ$.

The pumping direction $s \in \{-1, +1\}$ uses hysteresis on $v = \dot{\theta}_1 \cos\theta_1$ to eliminate sign chatter near zero velocity:

$$s[k] = \begin{cases} \operatorname{sign}(\dot{\theta}_1 \cos\theta_1), & |\dot{\theta}_1 \cos\theta_1| > 1.2\text{ rad/s} \\ s[k-1], & \text{otherwise} \end{cases}$$

The arm torque during normal pumping is:

$$u_{\text{pump}} = \operatorname{sat}_{[-u_{\text{sw}},\, u_{\text{sw}}]}\!\left(\text{sw\_dir}\cdot k_E u_{\text{sw}} \frac{E_{\text{ref}} - E}{E_{\text{ref}}}\, s - k_c \theta_{0,e} - k_{cd}\dot{\theta}_0\right)$$

### 4.2 Cable-Safe Right/Left Reversal (`wall_lock` Hysteresis)

Without hysteresis, a hard arm boundary $|\theta_{0,e}| > \theta_{0,\max}$ reverses torque for only one sample (`5 ms`) and chatters against the wall. The `wall_lock` latch (`wl ∈ {-1, 0, +1}`) enforces clean right/left sweeps:
- When $\theta_{0,e} > +\theta_{0,\max}$ (`+1.6 rad ≈ +92°`), `wl` latches to `-1` and applies $u = -u_{\text{sw}}$ until the arm returns inside $+0.5\,\theta_{0,\max}$ (`+46°`).
- Symmetrically, when $\theta_{0,e} < -\theta_{0,\max}$, `wl` latches to `+1` until $\theta_{0,e} > -0.5\,\theta_{0,\max}$.

**Verified Swing-Up Parameters:** $u_{\text{sw}} = 0.045\text{ N}\cdot\text{m}$ (`100%` PWM), $k_E = 6.0$, $k_c = 2.0\times 10^{-3}\text{ N}\cdot\text{m/rad}$, $k_{cd} = 5.0\times 10^{-4}\text{ N}\cdot\text{m}\cdot\text{s/rad}$, $\theta_{0,\max} = 1.6\text{ rad}$.

---

## 5. Balancing Controllers: Design & Gain Calculation

All three balancing controllers share the same state vector $x = [\theta_{0,e},\; \dot{\theta}_0,\; \alpha,\; \dot{\theta}_1]^T$, torque saturation $|u| \le 0.05\text{ N}\cdot\text{m}$, and `200 Hz` sample rate, and can be switched **live** while balancing upright.

### 5.1 Discrete Linear Quadratic Regulator (LQR)

LQR minimizes the infinite-horizon discrete quadratic cost:

$$J = \sum_{k=0}^{\infty} \left(x[k]^T Q x[k] + u[k]^T R u[k]\right), \qquad u[k] = -K_{\text{LQR}}\, x[k]$$

with weighting matrices from the project design (`matlab_lqr_workspace.mat`):

$$Q = \operatorname{diag}(10,\; 5,\; 100,\; 10), \qquad R = 1$$

- **Why Discrete `dlqr` is Essential:** Continuous `lqr(A, B, Q, R)` produces $K_{\text{cont}} \approx [-3.16, -2.80, -84.7, -7.33]$ with a closed-loop pole at $-1.78 \times 10^5\text{ rad/s}$, which is violently unstable when sampled at `200 Hz` ($\max|\lambda_d| \gg 1$). Solving the Discrete Algebraic Riccati Equation (`dlqr(A_d, B_d, Q, R)`) at $T_s = 0.005\text{ s}$ yields the hardware-optimal stable gain:

$$K_{\text{LQR}} = \begin{bmatrix} -0.00253 & -0.00246 & -0.07991 & -0.00637 \end{bmatrix}$$

- **Closed-loop discrete poles:** $z \in \{0.0000,\; 0.9930,\; 0.9539 \pm 0.0199j\}$, spectral radius $\max|\lambda_d| = 0.99295 < 1$.

### 5.2 Discrete Pole Placement (PP)

State feedback $u[k] = -K_{\text{PP}}\, x[k]$ places the closed-loop eigenvalues of $(A_d - B_d K_{\text{PP}})$ directly at desired $z$-plane locations via MATLAB's `place()`:

- **Hardware Tuning Insight:** The initial continuous-time baseline poles `[-7±7j, -25, -30]` produced $K = [-0.00901, -0.00216, -0.05650, -0.00384]$, whose arm gain (`-0.00901`) was `3.6×` too aggressive for the `34:1` gearmotor (causing arm runaway/backlash chatter) while pendulum damping was too weak.
- **Hardware-Verified Discrete Poles:** Placing a calm arm pole at $z = 0.9930$ ($\approx -1.4\text{ rad/s}$), well-damped pendulum poles at $z = 0.956 \pm 0.018j$, and a fast inner pole at $z = 0.15$ via `place(A_d, B_d, [0.15, 0.9930, 0.956±0.018j])` yields:

$$K_{\text{PP}} = \begin{bmatrix} -0.00191 & -0.00195 & -0.06662 & -0.00525 \end{bmatrix}$$

- **Closed-loop spectral radius:** $\max|\lambda_d| = 0.99300 < 1$ — smooth, zero-shake upright stabilization on hardware.

### 5.3 Cascaded PID Controller

Because a Furuta pendulum is a single-input, two-output (SITO) non-minimum-phase plant, a two-loop cascaded PID architecture is used:

1. **Outer Loop (Arm Position PD → Pendulum Tilt Setpoint):**

$$\alpha_{\text{ref}} = \operatorname{sat}_{[-\alpha_{\max},\, \alpha_{\max}]}\!\left(K_{p,\text{out}}\,\theta_{0,e} + K_{d,\text{out}}\,\dot{\theta}_0\right)$$

2. **Inner Loop (Pendulum Angle PID with Anti-Windup):**

$$e = \alpha - \alpha_{\text{ref}}, \qquad u = \operatorname{sat}_{[-u_{\max},\, u_{\max}]}\!\left(K_{p,\text{in}}\,e + K_{i,\text{in}}\,I + K_{d,\text{in}}\,\dot{\theta}_1\right)$$

$$I[k+1] = \operatorname{sat}_{[-I_{\max},\, I_{\max}]}\!\left(I[k] + e[k]\,T_s\right) \quad \text{when } |u| < u_{\max}$$

- **Hardware Tuning Insight:** Large integral gain (`Ki_in = 0.05`) combined with tight outer-loop clamping (`0.15 rad`) caused integrator windup on the real `1–2°` vertical offset, forcing continuous one-way arm rotation ("fan effect"). Matching the proportional/derivative ratios to the proven LQR dynamics and using a gentle, tightly clamped integral trim resolved this completely:
  - **Inner Loop:** $K_{p,\text{in}} = 0.080$, $K_{i,\text{in}} = 0.002$, $K_{d,\text{in}} = 0.0064$, $I_{\max} = 0.08\text{ rad}\cdot\text{s}$
  - **Outer Loop:** $K_{p,\text{out}} = -0.032$, $K_{d,\text{out}} = -0.031$, $\alpha_{\max} = 0.30\text{ rad}$

---

## 6. Stateflow Supervisory Architecture

The hybrid supervisor (`Pendulum_Supervisor` in `furuta_mega2560.slx` and `hybridAssembly.slx`) coordinates safety startup, encoder auto-zeroing, energy swing-up, live controller switching, and fault recovery at `200 Hz`:

```mermaid
stateDiagram-v2
    [*] --> Stop
    Stop --> Active : "[enable] / latch theta0_ref, theta1_ref"
    Active --> Stop : "[~enable]"

    state Active {
        [*] --> Swing_mode
        Swing_mode --> Balance : "[|alpha| < 0.55 && |theta1_dot| < 18.0]"
        Swing_mode --> Recovery_mode : "[|theta1_dot| >= 80.0 || after(600, sec)]"
        Balance --> Swing_mode : "[|alpha| > 0.80 || |theta1_dot| > 20.0]"
        Recovery_mode --> Swing_mode : "[|theta1_dot| <= 6.0 && |alpha| >= 1.92]"

        state Balance {
            [*] --> Select
            Select --> LQR_mode : "[ctrl_select >= 1.5]"
            Select --> PID_mode : "[ctrl_select >= 0.5]"
            Select --> PP_mode : "[default]"
            LQR_mode --> PP_mode : "[ctrl_select < 0.5]"
            LQR_mode --> PID_mode : "[0.5 <= ctrl_select < 1.5]"
            PP_mode --> PID_mode : "[0.5 <= ctrl_select < 1.5]"
            PP_mode --> LQR_mode : "[ctrl_select >= 1.5]"
            PID_mode --> PP_mode : "[ctrl_select < 0.5]"
            PID_mode --> LQR_mode : "[ctrl_select >= 1.5]"
        }
    }
```

### Key Supervisory Safeguards
- **Safe Boot (`Stop`, `state_id = 1`):** Motor output is forced to $u = 0$ until explicitly enabled. `alpha` is still computed continuously so sensor alignment can be inspected before enabling.
- **Auto-Zero on Enable (`Stop → Active`):** Latches both $\theta_{0,\text{ref}} = \theta_0$ and $\theta_{1,\text{ref}} = \theta_1$ on every run start, eliminating any residual offset between runs.
- **Hysteresis Capture/Release (`Swing_mode ↔ Balance`):** Enters `Balance` (`state_id = 3`) inside $|\alpha| < 0.55\text{ rad}$ (`31.5°`) and $|\dot{\theta}_1| < 18\text{ rad/s}$, and only releases back to `Swing_mode` (`state_id = 2`) beyond $|\alpha| > 0.80\text{ rad}$ (`45.8°`) or $|\dot{\theta}_1| > 20\text{ rad/s}$ — preventing rapid mode chattering.
- **Arm Reference Latch on Catch:** On entering `Balance`, $\theta_{0,\text{ref}} = \theta_0$ is latched so the balancing controller stabilizes around the arm's actual catch angle rather than jerking back to `0°`.
- **Bumpless Live Switching:** Switching between `LQR` (`ctrl_id = 4`), `PP` (`ctrl_id = 2`), and `PID` (`ctrl_id = 3`) happens instantaneously inside `Balance` without dropping the pendulum (`pid_I` resets cleanly on `PID_mode` entry).

---

## 7. Quantitative Performance Analysis & Comparison

All three hardware-verified controllers were benchmarked over an `8.0 s` full swing-up-to-balance maneuver on `hybridAssembly.slx` using `analyze_controllers.m`.

### 7.1 Quantitative Metrics Table

| Metric | **Discrete LQR** | **Discrete PP** | **Cascaded PID** | Best Performer |
|---|---:|---:|---:|---|
| **Sustained Capture Time** $t_{\text{cap}}$ | `0.535 s` | `0.535 s` | `0.535 s` | Tie (shared swing-up) |
| **Settling Time ($\pm 2^\circ$ after capture)** | `0.220 s` | **`0.215 s`** | `0.345 s` | **PP / LQR** (~37% faster) |
| **Max Balance Tilt (Post-Capture)** | `30.87°` | `30.57°` | **`24.87°`** | **PID** (`6°` less catch dip) |
| **Steady-State RMS Error** $\text{RMS}(\alpha)$ | `0.161°` | `0.161°` | **`0.160°`** | Tie (all `< 0.2°`) |
| **Steady-State Arm Drift** | `0.166°` | `0.187°` | **`0.039°`** | **PID** (integral trim) |
| **Peak Torque** $\max|u|$ | `0.050 N·m` | `0.050 N·m` | `0.050 N·m` | Tie (saturation limit) |
| **Balance RMS Control Effort** $\text{RMS}(u)$ | `2.46 mN·m` | `2.25 mN·m` | **`1.72 mN·m`** | **PID** (30% lower effort) |
| **Total Control Energy** $\int u^2\,dt$ | `1.001e-3` | `0.993e-3` | **`0.978e-3`** | **PID** |
| **Closed-Loop Spectral Radius** $\max|\lambda_d|$ | **`0.99295`** | `0.99300` | N/A (nonlinear clamp) | **LQR** |

### 7.2 Time-Domain & Metric Comparison Plots

![Furuta Pendulum Time-Domain Comparison](performance_comparison.png)

![Furuta Pendulum Quantitative Metrics Bar Chart](performance_metrics_bar.png)

### 7.3 Engineering Trade-Off Summary

| Criterion | **Discrete LQR** | **Discrete Pole Placement (PP)** | **Cascaded PID** |
|---|---|---|---|
| **Design Basis** | Optimal cost minimization ($Q, R$) via `dlqr` | Direct closed-loop pole assignment via `place` | Dual-loop PD (arm) + PID (pendulum) |
| **Transient Speed** | Very fast (`0.220 s` settling) | Fastest (`0.215 s` settling) | Slightly slower, smoother (`0.345 s`) |
| **Control Effort** | Moderate-high (`2.46 mN·m` RMS) | Moderate (`2.25 mN·m` RMS) | Lowest (`1.72 mN·m` RMS) |
| **Steady-State Offset Rejection** | Small static lean on unmodeled bias | Small static lean on unmodeled bias | **Best** (integral term trims bias, `0.039°` arm drift) |
| **Sensitivity to Gear Backlash** | Very robust | Sensitive if arm pole is placed too fast (solved at $z = 0.993$) | Sensitive if $K_i$ is too high (solved at $K_i = 0.002$) |
| **Ease of Tuning on Hardware** | **Easiest** (intuitive $Q/R$ weights) | Medium (requires discrete $z$-pole intuition) | Medium-Hard (6 coupled gains + anti-windup) |
| **Recommended Role** | Best all-around default & disturbance rejection | Best when exact closed-loop pole specs are required | Best for smooth, low-effort steady-state hold |

---

## 8. 3D Digital Twin & Standalone Control Dashboard

To monitor and control the physical pendulum without Simulink Monitor & Tune, `furuta_dashboard.m` provides a standalone MATLAB GUI with:
- **Real-Time 3D Digital Twin:** Live 3D kinematic rendering of the motor base, rotating arm ($L_0$), blue optical encoder hub, swinging pendulum rod, color-coded state bob (`Gray = STOP`, `Amber = SWING-UP`, `Green = BALANCE`, `Red = RECOVERY`), and 3D tip trajectory trail.
- **Direct `COM10` Control (`115200` baud):** One-click `Connect COM`, `START / RUN` ↔ `STOP MOTOR`, and live `LQR` / `PP` / `PID` switching.
- **Live Telemetry & Recording:** `20 Hz` rolling strip charts for $\alpha(t)$, $\theta_0(t)$, and PWM, numeric sensor readouts (including `hwq_missed` health check), and one-click `.mat` hardware run recording.
- **Offline `Sim Replay` Mode:** Replays saved LQR, PP, and PID trajectories from `performance_comparison.mat` for presentations without hardware attached.

---

## 9. Submission File Inventory

| File | Purpose |
|---|---|
| `FURUTA_PENDULUM_PROJECT_REPORT.md` | This complete engineering report |
| `README_SUBMISSION.md` | Quick-start commands, wiring table, and gain reference |
| `furuta_mega2560.slx` / `build_furuta_arduino_model.m` | Full Arduino Mega 2560 Simulink model (LQR/PP/PID + Swing-Up + Direct COM) |
| `furuta_swingup_only.slx` / `build_furuta_swingup_only.m` | Standalone swing-up verification model |
| `hybridAssembly.slx` / `setup_pendulum_sim.m` | 3D Simscape Multibody simulation with LQR, PP, and PID |
| `pendulum_params.m` / `pendulum_hw_params.m` | Model and hardware-verified controller & calibration parameters |
| `furuta_verified_params.mat` / `verified_parameters.csv` | Frozen snapshot of all 41 verified parameters |
| `hwq_encoder.h` / `hwq_encoder.cpp` | Direct-port AVR (`PIND`) fast quadrature ISR for Mega 2560 |
| `hw_serial_link.h` / `hw_serial_link.cpp` | Standalone `115200` baud `COM10` telemetry & command driver |
| `analyze_controllers.m` | Automated 3-controller benchmark & report figure generator |
| `performance_comparison.png` / `performance_metrics_bar.png` | Publication-ready comparison plots |
| `performance_comparison.csv` / `performance_comparison.mat` | Quantitative metrics table & replay time-series |
| `furuta_dashboard.m` | Interactive 3D Digital Twin & Standalone Control Dashboard |
| `save_project_parameters.m` | Exports `furuta_verified_params.mat` and `verified_parameters.csv` |
| `test_hardware_matlab.m` / `live_encoder_and_swing_check.m` | Bench encoder, deadzone, and polarity diagnostic scripts |
