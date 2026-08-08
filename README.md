# Fractional-Order PID (FOPID) Quadrotor Flight Control & Research Suite

![License](https://img.shields.io/badge/License-MIT-blue.svg)
![Python](https://img.shields.io/badge/Python-3.10%2B-green.svg)
![Node.js](https://img.shields.io/badge/Node.js-18%2B-brightgreen.svg)
![Build](https://img.shields.io/badge/Build-Passing-success.svg)

> **Synthesized from Delgado-Reyes et al. & Rosmadi/Devan et al.** (Tello EDU FOPID Research Paper), cross-checked against 6-DOF non-linear flight dynamics.

An end-to-end, high-performance simulation and research platform for **Fractional-Order PID ($PI^\alpha D^\beta$) Control** applied to a 6-DOF Quadrotor Unmanned Aerial Vehicle (UAV). This codebase includes a pure-Python zero-dependency numerical simulation engine, a multithreaded fast HTTP server with RAM caching, and an interactive glassmorphic web dashboard with live flight simulation capabilities.

---

## 🌟 Key Highlights & Features

- **6-DOF Rigid Body Quadrotor Dynamics**: Complete 12-state Newton-Euler non-linear physical model ($m=1.3\text{ kg}, I_{xx}=I_{yy}=0.02\text{ kg}\cdot\text{m}^2, I_{zz}=0.04\text{ kg}\cdot\text{m}^2, l=0.25\text{ m}$).
- **Hover Linearization & Integer-Order Plant**: Analytical $A$ ($12 \times 12$) and $B$ ($12 \times 4$) state-space matrices derived at hover. Physical plant is kept strictly **integer-order**; fractional calculus is applied inside the controller.
- **Refined Oustaloup Filter**: Discrete-time state-space approximation ($N=4$, $[10^{-2}, 50]\text{ rad/s}$) for continuous fractional operators $s^{-\alpha}$ ($\alpha=0.98$) and $s^\beta$ ($\beta=0.02$).
- **Multi-Controller Architectures**:
  1. Classical Integer-Order PID ($PI^1 D^1$).
  2. Decoupled SISO Fractional-Order PID ($PI^\alpha D^\beta$).
  3. Novel Coupled MIMO Fractional State-Feedback ($U(t) = -K_p X(t) - K_i D_t^{-\alpha} X(t)$).
- **Actuator Fault Allocation Matrix ($\Gamma$)**: "+" Configuration control allocation mapping $(u, \tau_\phi, \tau_\theta, \tau_\psi) \to (f_1, f_2, f_3, f_4)$ with health matrix $\Gamma = \text{diag}(\gamma_1, \gamma_2, \gamma_3, \gamma_4)$.
- **Matignon's Stability Criterion**: Verifies $|\arg(\lambda)| > \alpha \pi / 2 = 88.20^\circ$ for closed-loop poles.
- **RK4 Fixed-Step Numerical Solver**: 4th-order Runge-Kutta integrator running at 40 Hz ($\Delta t = 0.025\text{ s}$).
- **Differential Evolution Optimizer**: Automatic tuning of $(K_p, K_i, K_d, \alpha, \beta)$ to minimize IAE + Control Effort.
- **Ultra-Fast Web & API Server**: In-memory RAM caching, Gzip compression, ETag / 304 support, and live `/api/simulate` & `/api/results` endpoints.

---

## 📊 Comparative Performance Benchmarks

Hover trajectory tracking performance comparison at setpoint $P_{\text{ref1}} = (22.94, 22.65, 11.40)\text{ m}$:

| Metric / Scenario | Classical PID ($PI^1 D^1$) | Decoupled FOPID ($PI^\alpha D^\beta$) | Advantage of FOPID |
| :--- | :---: | :---: | :---: |
| **3D Position MSE ($m^2$)** | 29.04 $m^2$ | **28.76 $m^2$** | **Lower Tracking Error** |
| **Max Altitude Overshoot (%)** | 15.67% | **7.09%** | **55% Overshoot Reduction** |
| **Settling Time ($2\%$)** | 12.93 s | **10.48 s** | **19% Faster Convergence** |
| **Rise Time ($10\%\dots90\%$)** | 1.48 s | **1.45 s** | Faster Response |
| **Matignon Stability** | Stable ($122.01^\circ > 88.2^\circ$) | **Stable ($158.55^\circ > 88.2^\circ$)** | **Higher Stability Margin** |

---

## 🏗️ Repository Architecture

```
fractional_order_pid_controller_simulation_and_reserch_work/
├── simulation/
│   ├── __init__.py         # Package interface & symbol exports
│   ├── matrix.py           # Zero-dependency linear algebra & complex phase engine
│   ├── plant.py            # Prompts 1-3: 12-State Newton-Euler Dynamics & Linearization
│   ├── oustaloup.py        # Prompt 4: Refined Oustaloup Continuous Filter
│   ├── controller.py       # Prompts 4 & 12: PID, SISO FOPID, & MIMO Coupled FOPID
│   ├── allocation.py       # Prompt 5: Control Allocation & Actuator Fault Matrix Gamma
│   ├── stability.py        # Prompt 6: Matignon's Fractional Stability Criterion
│   ├── solver.py           # Prompts 7-9: Fixed-Step RK4 ODE Integrator (dt=0.025s)
│   ├── optimizer.py        # Prompt 10: Differential Evolution Parameter Optimizer
│   └── metrics.py          # Prompt 11: MSE, Overshoot, Settling Time, Rise/Recovery Time
├── run_simulation.py       # Master driver script for Prompts 1-12
├── simulation_results.json # Verified simulation benchmark output JSON
├── index.html              # Modern glassmorphism web dashboard UI
├── styles.css              # Custom CSS design system (Dark/Light themes)
├── js/app.js               # Web app logic & interactive simulator canvas
├── server.js               # Node.js high-performance static & API server
├── server.py               # Python multithreaded static & API server
├── HOW_TO_RUN.md           # Step-by-step execution & API guide
└── README.md               # Complete project documentation
```

---

## 🚀 Quick Start Guide

For full instructions on running the simulation engine, web server, and API endpoints, please see **[HOW_TO_RUN.md](file:///c:/Users/saisi/OneDrive/Desktop/arun_sir_uav_reserch/HOW_TO_RUN.md)**.

### 1. Run the Python Simulation Engine

```bash
python run_simulation.py
```

### 2. Launch the Web Dashboard & API Server

Using Python:
```bash
python server.py
```

Or using Node.js:
```bash
node server.js
```

Open your browser at `http://localhost:3000` to view the interactive dashboard.

---

## 📜 License

This project is open-source under the **MIT License**.