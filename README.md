# Closed-Loop CC-CV Synchronous Buck Converter for EV Fast Charging

MATLAB simulation, small-signal control design (Laplace & Tustin Z-domain), 50 kHz switching-ripple verification, and semiconductor switch loss analysis for a **400 V to 72 V (84 V max), 60 A (5 kW class)** EV battery fast charger.

---

## System Specifications

| Parameter | Value | Notes |
| :--- | :--- | :--- |
| **Input DC Bus ($V_{in}$)** | 400 V | Typical PFC / Active Front-End DC link |
| **Battery Pack** | 72 V nom / 84 V max (15 Ah) | 20S Li-ion (NMC), 1-RC Thevenin + lumped thermal model |
| **Charging Profile** | 60 A CC $\rightarrow$ 84.0 V CV | 4C fast-charge rate; terminates at 3.0 A (C/20) |
| **Switching Frequency ($f_{sw}$)** | 50 kHz | $T_{sw} = 20\,\mu\text{s}$ |
| **Output Inductor ($L$)** | $100\,\mu\text{H}$ ($R_L = 12\text{ m}\Omega$) | Analytical $L_{\min} = 98.40\,\mu\text{H}$ (for 20% $\Delta I_L$) |
| **Output Capacitor ($C$)** | $100\,\mu\text{F}$ ($R_C = 15\text{ m}\Omega$) | Analytical $C_{\min} = 83.33\,\mu\text{F}$ (for $<0.5\%$ $\Delta V_o$) |

---

## Key Simulation Results

### 1. Closed-Loop CC-CV Fast Charging (20% $\rightarrow$ ~99% SOC)
* **CC $\rightarrow$ CV Transition:** 9.86 min
* **Total Charge Time:** 16.32 min
* **Peak Pack Temperature:** 57.94 °C (from 25.0 °C ambient with active cooling)

![CC-CV Charging Profile](results/cc_cv_charging_profile.png)

### 2. Laplace ($s$-domain) & Tustin ($z$-domain) Control Design
* **CC Current Loop ($G_{id}(s)$):** $K_{p,i} = 0.00524$, $K_{i,i} = 21.93$ $\rightarrow$ $f_c = 3386.3\text{ Hz}$, $\text{PM} = 80.5^\circ$
* **CV Voltage Loop ($G_{vd}(s)$):** $K_{p,v} = 0.01500$, $K_{i,v} = 25.00$ $\rightarrow$ $f_c = 529.3\text{ Hz}$, $\text{PM} = 73.3^\circ$
* **Z-Domain Discretization (Tustin, $T_s = 20\,\mu\text{s}$):** $b_0 = 0.005455$, $b_1 = -0.005017$

![Bode Control Design](results/bode_control_design.png)

### 3. 50 kHz Switching-Level Ripple Verification
* **Inductor Current Ripple ($\Delta I_L$):** 12.93 A simulated (12.42 A analytical)
* **Output Voltage Ripple ($\Delta V_o$):** 0.233 V simulated (0.497 V analytical worst-case)

![Switching Ripple Zoom](results/switching_ripple_zoom.png)

### 4. Semiconductor Switch Trade-Off (4.5 kW, 50 kHz)

| Switch Technology | Conduction Loss | Switching Loss | Efficiency | Verdict |
| :--- | :---: | :---: | :---: | :--- |
| **SiC MOSFET** | 90.0 W | 22.5 W | **96.66%** | **Best choice** (low $R_{ds(on)}$, zero tail current) |
| **Si SJ-MOSFET** | 162.0 W | 62.5 W | 94.39% | Higher $R_{ds(on)}$ & $Q_{rr}$ loss at 60 A |
| **Si IGBT + Diode** | 81.9 W | 140.0 W | 94.44% | Tail current causes high $E_{sw}$ at 50 kHz |
| **SCR / Thyristor** | — | — | — | Unsuitable ($t_q \approx 20\text{--}50\,\mu\text{s} > T_{sw}$, needs commutation) |

![Switch Loss Comparison](results/switch_loss_comparison.png)

---

## Repository Structure

```text
ev-cc-cv-buck-charger/
├── main_simulation.m               # Entry point: runs all modules & saves plots
├── src/
│   ├── converter_params.m          # Electrical, battery & thermal parameters
│   ├── battery_ocv.m               # 20S Li-ion OCV-SOC lookup curve
│   ├── design_controller.m         # Laplace plant, PI tuning & Tustin Z-transform
│   ├── simulate_cc_cv_charging.m   # Full CC-CV charging + thermal simulation
│   ├── simulate_switching_ripple.m # 50 kHz PWM switching-level verification
│   └── switch_loss_comparison.m    # SiC vs Si MOSFET vs IGBT vs SCR analysis
├── results/                        # Auto-generated PNG figures
├── docs/
│   └── INTERVIEW_CHEATSHEET.md     # Quick formulas & interview Q&A prep
└── .gitignore
```

## How to Run

1. Open MATLAB (no external toolboxes required).
2. Navigate to the repository root and run:
   ```matlab
   main_simulation
   ```
3. All plots are automatically exported to `results/`.
