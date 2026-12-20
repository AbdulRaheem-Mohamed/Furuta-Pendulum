# Furuta Rotary Inverted Pendulum — Simulation, Hardware & Digital Twin Package

**Target Hardware:** Arduino Mega 2560 (`COM10`) + 12 V 250 RPM DC Gearmotor (`34:1`, `374 PPR / 1496 CPR`) + `600 PPR` (`2400 CPR`) Incremental Optical Pendulum Encoder (with external `4.7 kΩ` pull-ups) + H-Bridge (`L298N / TB6612FNG`)  
**Sample Rate:** `200 Hz` (`ctl_Ts = 0.005 s`) | **Controllers:** Energy Swing-Up + **LQR**, **Pole Placement (PP)**, and **Cascaded PID**

---

## 1. Quick Start (MATLAB R2025b)

```matlab
cd('C:\Users\akotp\.gemini\antigravity\scratch\FurutaPendulum_Arduino')
```

| Task | Command in MATLAB |
|---|---|
| **Run Real Hardware (LQR / PP / PID + Swing-Up)** | `pendulum_hw_params; open_system('furuta_mega2560')` → Hardware tab → **Monitor & Tune** |
| **Launch 3D Digital Twin & Control Dashboard** | `furuta_dashboard` |
| **Run 3-Controller Performance Analysis** | `[tbl, traces] = analyze_controllers(10, true)` |
| **Run Simscape Multibody Simulation** | `pendulum_hw_params; open_system('hybridAssembly')` → **Run** |
| **Save / Export All Verified Parameters** | `save_project_parameters` |
| **Standalone Swing-Up Only Test** | `pendulum_hw_params; open_system('furuta_swingup_only')` → **Monitor & Tune** |

---

## 2. Project Files

### Core Models & Parameters
- `pendulum_params.m` — Physical body parameters, linearized state-space (`lqr_A`, `lqr_B`), 200 Hz discrete `dlqr` (`lqr_K`), baseline PP & PID gains, and swing-up parameters.
- `pendulum_hw_params.m` — All verified Arduino Mega 2560 pins, encoder CPRs, sign conventions, `25 Hz` velocity filter, H-bridge torque-to-PWM mapping, and hardware-tuned **LQR**, **PP**, **PID**, and **Swing-Up** parameters.
- `furuta_verified_params.mat` & `verified_parameters.csv` — Frozen snapshot of all 41 verified parameters for submission.
- `furuta_mega2560.slx` *(built by `build_furuta_arduino_model.m`)* — Full Arduino Mega 2560 real-time controller (External Mode at `115200` baud, 10 Hz telemetry, auto-zero on enable, live switching between LQR / PP / PID).
- `furuta_swingup_only.slx` *(built by `build_furuta_swingup_only.m`)* — Standalone right/left swing-up test model.
- `hybridAssembly.slx` — Simscape Multibody 3D mechanical simulation with LQR, PP, and PID.

### Fast Mega 2560 Quadrature Driver
- `hwq_encoder.h` & `hwq_encoder.cpp` — Direct AVR `PIND` port-register quadrature ISR (`D18 = PD3`, `D19 = PD2`) reading in 2 CPU cycles (~0.125 µs) with 16-state transition table, atomic 32-bit `hwq_read`, and `hwq_missed` edge counter (`0` missed edges on hardware).

### Performance Analysis & Digital Twin
- `analyze_controllers.m` — Runs LQR, PP, and PID and exports `performance_comparison.png`, `performance_metrics_bar.png`, `performance_comparison.csv`, and `performance_comparison.mat`.
- `furuta_dashboard.m` — Interactive **3D Digital Twin & Control Dashboard** supporting both **Live Hardware** (start/stop, live LQR/PP/PID switching, 3D animation, telemetry charts, `.mat` run recording) and **Offline Sim Replay**.

---

## 3. Arduino Mega 2560 Wiring

| Signal | Mega 2560 Pin | Notes |
|---|---|---|
| Arm Motor Encoder Ch A / Ch B | **`D2`** / **`D3`** | `INT4` / `INT5`, `1496 CPR` (4× quadrature) |
| Pendulum Encoder Ch A / Ch B | **`D18`** / **`D19`** | `INT3` / `INT2`, `2400 CPR`, **external `4.7 kΩ` pull-up to `5V` on each pin** |
| H-Bridge PWM (`ENA` / `PWMA`) | **`D9`** | Timer2 PWM (`0–255`) |
| H-Bridge Direction (`IN1` / `IN2`) | **`D7`** / **`D8`** | Digital outputs (`hw_motor_dir_sign = +1`) |
| Power & Ground | `12 V` to H-Bridge, common `GND` | Pendulum encoder `GND` wired directly to Arduino `GND` |

---

## 4. Verified Controller Gains (`200 Hz`, `hw_T_max = 0.045 N·m`)

| Controller | Law / Gains |
|---|---|
| **LQR** (`ctrl_id = 4`) | `dlqr` (`Q = diag([10, 5, 100, 10])`, `R = 1`): `K = [-0.00253, -0.00246, -0.07991, -0.00637]` |
| **Pole Placement** (`ctrl_id = 2`) | `place` (`z = [0.15, 0.993, 0.956 ± 0.018j]`): `K = [-0.00191, -0.00195, -0.06662, -0.00525]` |
| **Cascaded PID** (`ctrl_id = 3`) | Inner: `Kp = 0.080`, `Ki = 0.002`, `Kd = 0.0064`; Outer: `Kp = -0.032`, `Kd = -0.031` |
| **Swing-Up** (`ctrl_id = 1`) | Energy pump + `wall_lock` (`±1.6 rad`): `sw_umax = 0.045`, `sw_kE = 6.0`, `sw_kc = 0.002`, `sw_kcd = 5e-4` |
