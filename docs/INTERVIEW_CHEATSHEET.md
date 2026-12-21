# Interview Cheat Sheet: EV Fast-Charger Buck Converter

Use this 1-page guide to defend every design decision in your Clean Electric interview.

---

## 1. Elevator Pitch (30 Seconds)
> *"I simulated a closed-loop 400 V to 72 V (84 V max), 60 A synchronous buck converter in MATLAB for fast-charging a 20S 15 Ah Li-ion EV pack. I derived the small-signal Laplace-domain plant models $G_{id}(s)$ and $G_{vd}(s)$, tuned PI controllers for CC and CV modes, discretized them via the Tustin Z-transform for 50 kHz digital control, and benchmarked SiC MOSFET, Si MOSFET, IGBT, and SCR losses."*

---

## 2. Why These Specs?
* **400 V DC Input:** Standard DC bus after a 3-phase PFC / Active Front-End stage in EV DC fast chargers.
* **72 V Nominal / 84 V Max (20S Li-ion):** Common Light Electric Vehicle (2W/3W) pack voltage.
* **60 A CC (4C rate for 15 Ah):** Demonstrates high-current fast charging (~12–15 min target) where thermal management ($I^2 R$ loss) and converter efficiency matter.
* **$f_{sw} = 50\text{ kHz}$:** High enough to keep $L$ ($100\,\mu\text{H}$) and $C$ ($47\,\mu\text{F}$) compact, low enough to keep switching losses reasonable.

---

## 3. Passive Sizing Formulas (Know These Cold)
* **Duty Cycle:** $D = \frac{V_{out}}{V_{in}}$ (e.g., $\frac{72}{400} = 0.18$ nominal, $\frac{84}{400} = 0.21$ max).
* **Inductor ($L$):** Sized for ~20% peak-to-peak current ripple ($\Delta I_L = 12\text{ A}$):
  $$L = \frac{V_{out}(1 - D)}{f_{sw} \cdot \Delta I_L}$$
* **Output Capacitor ($C$):** Sized for $<0.5\%$ voltage ripple:
  $$C \ge \frac{\Delta I_L}{8 f_{sw} \Delta V_o}$$
  *(Note: In practice, capacitor ESR $R_C$ often dominates $\Delta V_o \approx \Delta I_L R_C$.)*

---

## 4. Control & OA Math (Laplace + Z-Transform)
* **Why CC-CV?**
  * **CC (Constant Current, 60 A):** Charges the battery rapidly at max safe current while voltage rises.
  * **CV (Constant Voltage, 84.0 V):** Prevents overcharging/lithium plating once terminal voltage hits $V_{max}$; current tapers down until $I_{bat} \le I_{term}$ ($0.05\text{C} = 3\text{ A}$).
* **Laplace ($s$-domain) Plant:**
  * Duty-to-inductor-current $G_{id}(s) = \frac{\hat{i}_L(s)}{\hat{d}(s)}$ has 2 poles (from $L$ and $C$) and 1 zero (from $C$ and load).
  * PI Controller: $C(s) = K_p + \frac{K_i}{s}$. Adding a zero via $K_i$ eliminates steady-state error; placing the zero well below crossover preserves $>60^\circ$ Phase Margin.
* **Z-Transform ($z$-domain) Digital Implementation:**
  * Discretized using **Tustin (Bilinear) Transform**: $s \leftarrow \frac{2}{T_s}\frac{z-1}{z+1}$.
  * Stability condition in $z$-plane: all closed-loop poles must lie **inside the unit circle** ($|z| < 1$).

---

## 5. Switch Selection & SCR Structure (Likely Interview Questions!)
### A. SCR (Thyristor) Structure & Working
* **Structure:** 4-layer **PNPN** semiconductor with 3 junctions ($J_1, J_2, J_3$) and 3 terminals: Anode (A), Cathode (K), Gate (G).
* **Operation:** Forward-blocking until gate pulse triggers regeneration (two-transistor PNP+NPN analogy). Once latched ($I_A > I_{latching}$), gate loses control; it only turns off when $I_A$ drops below **holding current ($I_H$)** (natural/line commutation in AC, or forced commutation in DC).
* **Why NOT SCR here?** Turn-off time $t_q \approx 20\text{--}50\,\mu\text{s}$, which is **longer than our $20\,\mu\text{s}$ switching period ($50\text{ kHz}$)**, and it cannot self-commutate in a DC-DC buck without bulky commutation circuits. SCRs are used in **high-power 50/60 Hz AC-DC rectifiers** or **solid-state DC breakers / crowbar protection**.

### B. Which Switch Where?
| Device | Best Application | Why |
| :--- | :--- | :--- |
| **SiC MOSFET** | **400 V–800 V EV Chargers & Traction Inverters (20–100+ kHz)** | Low $R_{ds(on)}$, zero tail current, very low $E_{sw}$, high thermal conductivity. **Best choice here.** |
| **Si SJ-MOSFET** | **< 400 V–600 V, moderate power, high $f_{sw}$** | Fast switching, but higher $R_{ds(on)}$ and body-diode $Q_{rr}$ losses than SiC at 60 A. |
| **IGBT** | **High voltage (> 600 V–1200 V), high current, < 20 kHz** | $V_{ce(sat)}$ scales better than $R_{ds(on)}$ at very high current, **but** minority-carrier tail current causes huge switching loss at 50 kHz. |
| **GaN HEMT** | **< 650 V ultra-high frequency (> 200 kHz) compact chargers** | Lowest $Q_g$ and $C_{oss}$, zero $Q_{rr}$, great for high power density. |
