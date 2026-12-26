# Engineering Analysis Report: Two-Timescale Tire Asperity Flash-Thermal & WLF Viscoelastic Slip Control

## Simple Summary

- **The Problem:** Motorsport and high-performance EV traction controllers treat tire friction as a function of bulk tread/carcass temperature or enforce a fixed slip ratio ($10\text{–}12\%$). Because elastomer thermal conductivity is very low, frictional power dissipated during high-slip corner exits concentrates inside a sub-millimeter surface skin, heating asperity tips above $160\,^\circ\text{C}$ ($> 132\,^\circ\text{C}$ reversion threshold) and permanently graining the rubber while the slow bulk carcass still looks cool.
- **The Hypothesis:** Separating the tire into three thermally coupled nodes ($C_{\text{flash}} \ll C_{\text{tread}} < C_{\text{carc}}$) and using the Williams-Landel-Ferry (WLF) master-curve shift $a_T(T_{\text{flash}})$ reveals an exact dynamic thermal bottleneck: aggressive early slip destroys the surface before heating the carcass, whereas bounding surface flash power keeps asperities intact while bulk hysteresis still heats the carcass smoothly.
- **The Fix:** **Flash-Power-Bounded WLF Viscoelastic Slip Control (`FT-VSC`)** integrates a real-time 3-node thermal observer (`hat_Tcarc`, `hat_Ttread`, `hat_Tflash`), restricts longitudinal slip velocity $\Delta v_x$ via a dynamic conduction-to-road/tread ceiling ($\sim 126\,^\circ\text{C}$ margin) combined with lateral cornering slip velocity $v_{y,\text{slip}}$, and schedules longitudinal slip along the temperature-dependent WLF viscoelastic loss peak.
- **The Result:** Verified in GNU Octave 8.4.0 (`1000 Hz` vs `2000 Hz` convergence delta $0.00108\%$), `FT-VSC` decreases peak flash skin temperature from $164.88\,^\circ\text{C}$ to $143.77\,^\circ\text{C}$ ($-21.11\,^\circ\text{C}$), cuts surface graining damage from $18.84\%$ to $3.51\%$, elevates mean effective grip $\mu$ by $+21.3\%$ ($0.842 \to 1.022$), raises mean corner-exit speed $+14.27\text{ km/h}$, and gains $+116.29\text{ m}$ ($+7.22\%$) total distance over an 8-sector stint.

---

## 1. Data Sources & Parameter Provenance

This study pairs published rubber thermo-viscoelastic physics with a synthesized benchmark RWD track vehicle testbed designed to isolate corner-exit thermal reversion.

### 1.1 Literature Foundations (Exact Cited Works & Physical Laws)
1. **Flash-Temperature Thermo-Frictional Tire Modeling:** Mavros, G. (2018), *A thermo-frictional tyre model including the effect of flash temperature*, Vehicle System Dynamics 57(5), DOI: [`10.1080/00423114.2018.1484147`](https://doi.org/10.1080/00423114.2018.1484147) ([Loughborough Repository PDF](https://repository.lboro.ac.uk/articles/A_thermo-frictional_tyre_model_including_the_effect_of_flash_temperature/9224234/files/16803722.pdf)). Provides the multi-layer surface/bulk thermal partition, low-conductivity flash capacitance separation, and surface-power-driven thermal softening laws.
2. **Viscoelastic WLF Shift & Multi-Scale Rubber Friction:** Persson, B. N. J., & Xu, R. (2025), *Rubber friction: Theory, mechanisms, and challenges*, *J. Chem. Phys.* 163(14):141001, [`arXiv:2507.18782v2`](https://arxiv.org/html/2507.18782v2) | [`AIP JCP`](https://pubs.aip.org/aip/jcp/article/163/14/141001/3366813/Rubber-friction-Theory-mechanisms-and-challenges). Establishes the Williams-Landel-Ferry universal shift constants ($C_1 = 17.44$, $C_2 = 51.6\text{ K}$ relative to glass transition $T_g$) and flash heating at high local slip velocities inside real contact spots.
3. **Combined-Slip Pacejka Formulation:** Extended Thermo-Viscoelastic Pacejka Tire Model ([`arXiv:2305.18422`](https://arxiv.org/pdf/2305.18422)) and FSAE TTC / Calspan TIRF parameter fitting pipeline ([`teasit/magic-formula-tyre-tool`](https://github.com/teasit/magic-formula-tyre-tool)).

### 1.2 Parameter Provenance Breakdown
| Category | Parameters in [`matlab/run_virtual_test.m`](../matlab/run_virtual_test.m) | Provenance |
| :--- | :--- | :--- |
| **WLF Master Curve Constants** | $C_1 = 17.44$, $C_2 = 51.6\text{ K}$, $T_g = -12.0\,^\circ\text{C}$, $T_{\text{ref0}} = 20.0\,^\circ\text{C}$, $v_0^* = 0.01\text{ m/s}$ | Universal WLF constants & SBR/racing-elastomer $T_g$ regime from Persson & Xu (2025) & polymer literature |
| **3-Node Thermal Capacitances & Conductances** | $C_{\text{carc}} = 4200\text{ J/K}$, $C_{\text{tread}} = 1650\text{ J/K}$, $C_{\text{flash}} = 14.0\text{ J/K}$, $G_{\text{tc}} = 58\text{ W/K}$, $G_{\text{ft}} = 105\text{ W/K}$, $G_{\text{road0}} = 48\text{ W/K}$, $T_{\text{rev}} = 132\,^\circ\text{C}$ | Structured after Mavros (2018) three-zone flash-skin / tread / carcass thermal resistance-capacitance physics calibrated to $\sim 0.2\text{ mm}$ elastomeric skin depth |
| **Synthesized GT/Sportscar Vehicle Benchmark** | $m = 1280\text{ kg}$, $L = 2.65\text{ m}$, $a = 1.43\text{ m}$, $h_{\text{cg}} = 0.43\text{ m}$, $R_w = 0.34\text{ m}$, $I_{w,r} = 2.60\text{ kg}\cdot\text{m}^2$, $P_{\text{eng}} = 490\text{ kW}$, $C_d A = 0.92\text{ m}^2$, $C_l A = 2.15\text{ m}^2$, Pacejka $B = 11.2, C = 1.85, E = 0.96, \mu_{\text{nom}} = 1.65$ | Representative synthesized rear-drive track coupe + semi-slick benchmark parameters (`T_carc(0) = 55 C`, `T_road = 30 C`, 8 sectors $\times 6.0\text{ s}$) |

---

## 2. Flaws in Conventional Traction Control

1. **Cold-Carcass Trap (Aggressive Early Slip Backfires):** Standard traction controllers inject higher wheel slip ($\kappa_{\text{target}} = 0.125$ when $T_{\text{carc}} < 75\,^\circ\text{C}$) trying to "switch on" cold tires. Because $C_{\text{flash}} = 14\text{ J/K}$ is $300\times$ smaller than $C_{\text{carc}} = 4200\text{ J/K}$, sliding energy immediately spikes $T_{\text{flash}}$ to $157.4\text{–}164.9\,^\circ\text{C}$ on sectors #1–#2 while $T_{\text{carc}}$ lags far behind.
2. **Blister/Graining Memory Hysteresis:** Once $T_{\text{flash}} > T_{\text{rev}} = 132\,^\circ\text{C}$, polymer chain scission and mechanical tearing irreversibly accumulate surface graining damage $D_{\text{grain}}$, permanently degrading grip across every subsequent corner (even after bulk temperature normalizes).
3. **Blindness to Lateral Slip Power:** During corner exits with simultaneous lateral acceleration $a_y(t) = \max(2.0, 14.5 - 3.2 t_{\text{loc}})$, total slip velocity $v_{\text{slip,tot}} = \sqrt{v_{\text{slip},x}^2 + v_{\text{slip},y}^2}$ already carries lateral friction dissipation; adding fixed $10.5\text{–}12.5\%$ longitudinal slip pushes $v_{\text{slip,tot}}$ off the WLF viscoelastic peak while overheating the skin.

---

## 3. Governing Physics & Control Equations

### 3.1 Three-Timescale Coupled Tire Thermal Network
Combined longitudinal/lateral frictional slip power splits into surface skin dissipation $W_{\text{surf}}$ and sub-surface cyclic shear heating $W_{\text{bulk}}$:
$$v_{\text{slip,tot}} = \sqrt{(w_r R_w - v)^2 + v_{\text{slip},y}^2}, \qquad \eta_{\text{surf}}(\kappa) = 0.25 + 0.50\left(1 - e^{-|\kappa|/0.08}\right)$$
$$W_{\text{surf}} = \eta_{\text{surf}} |F_{x,r}| v_{\text{slip,tot}}, \qquad W_{\text{bulk}} = (1 - \eta_{\text{surf}}) |F_{x,r}| v_{\text{slip,tot}}$$

The coupled 3-node thermal ODEs govern micro-asperity flash skin ($T_{\text{flash}}$), tread bulk ($T_{\text{tread}}$), and carcass/air cavity ($T_{\text{carc}}$):
$$C_{\text{flash}}\frac{dT_{\text{flash}}}{dt} = W_{\text{surf}} - G_{ft}(T_{\text{flash}} - T_{\text{tread}}) - G_{\text{road}}(v)(T_{\text{flash}} - T_{\text{road}})$$
$$C_{\text{tread}}\frac{dT_{\text{tread}}}{dt} = 0.70 W_{\text{bulk}} + G_{ft}(T_{\text{flash}} - T_{\text{tread}}) - G_{tc}(T_{\text{tread}} - T_{\text{carc}}) - h_{\text{conv}}(v)(T_{\text{tread}} - T_{\text{amb}})$$
$$C_{\text{carc}}\frac{dT_{\text{carc}}}{dt} = 0.30 W_{\text{bulk}} + 0.85 W_{\text{rr}} + G_{tc}(T_{\text{tread}} - T_{\text{carc}}) - 14.0(T_{\text{carc}} - T_{\text{amb}})$$

### 3.2 WLF Time-Temperature Viscoelastic Shift & Graining Degradation
Using the Williams-Landel-Ferry relation centered on $T_g = -12\,^\circ\text{C}$:
$$\log_{10} a_T(T_{\text{flash}}) = \frac{-C_1 (T_{\text{flash}} - T_g)}{C_2 + (T_{\text{flash}} - T_g)}, \qquad v^*(T_{\text{flash}}) = v_0^* \cdot 10^{\log_{10} a_{T,\text{ref}} - \log_{10} a_T(T_{\text{flash}})}$$
$$\mu_{\text{eff}} = \max(0.95, \mu_{\text{nom}} - k_{\text{load}} F_{z,r}) \cdot \left(0.72 + 0.30\, e^{-0.19 [\log_{10}(v_{\text{slip,tot}}/v^*)]^2}\right) \cdot f_{\text{carc}}(T_{\text{carc}}) \cdot f_{\text{rev}}(T_{\text{flash}}) \cdot (1 - D_{\text{grain}})$$
where thermal reversion drops smoothly via $f_{\text{rev}}(T_{\text{flash}}) = 0.62 + \frac{0.38}{1 + e^{(T_{\text{flash}} - 142)/5.5}}$, and graining evolves strictly above $T_{\text{rev}} = 132\,^\circ\text{C}$:
$$\frac{dD_{\text{grain}}}{dt} = \begin{cases} 0.011 \left(\dfrac{T_{\text{flash}} - T_{\text{rev}}}{22.0}\right)^{1.4}, & T_{\text{flash}} > T_{\text{rev}} \\ 0, & T_{\text{flash}} \le T_{\text{rev}} \end{cases}$$

### 3.3 `FT-VSC` Flash-Power-Bounded Optimal Slip Law
From the embedded 3-state observer ($\hat{T}_{\text{carc}}, \hat{T}_{\text{tread}}, \hat{T}_{\text{flash}}$) seeded with realistic $+1.5\,^\circ\text{C}$ initial uncertainty, `FT-VSC` computes the allowable steady-state flash conduction margin toward $T_{\text{safe}} = T_{\text{rev}} - 6.0\,^\circ\text{C} = 126.0\,^\circ\text{C}$:
$$P_{\text{surf,budget}} = \max\!\Big(1200,\, 0.88\big[G_{ft}(T_{\text{safe}} - \hat{T}_{\text{tread}}) + \hat{G}_{\text{road}}(T_{\text{safe}} - T_{\text{road}})\big]\Big)$$
$$v_{\text{slip,max}} = \frac{P_{\text{surf,budget}}}{\max(500, \max(F_{x,r}, 1500)\,\hat{\eta}_{\text{surf}})}, \qquad \kappa_{\text{flash,cap}} = \frac{\sqrt{\max(0.25^2,\, v_{\text{slip,max}}^2 - v_{\text{slip},y}^2)}}{\max(v, 5.0)}$$
$$\kappa_{\text{target}} = \min\!\big(\kappa_{\text{WLF}}(\hat{T}_{\text{carc}}),\; \max(0.036, \kappa_{\text{flash,cap}})\big)$$
Combined with a real-time WLF/Pacejka traction force estimator feeding the $8\text{ ms}$ drivetrain lag, the tire holds maximum longitudinal exit thrust without destroying the contact skin.

---

## 4. Simulink Model Architecture

[`simulink/build_and_run_simulink.m`](../simulink/build_and_run_simulink.m) programmatically creates `tire_flash_wlf_model.slx` configured with `ode4` fixed-step solver ($\Delta t = 0.001\text{ s}$, `StopTime = 48.0 s`):

```mermaid
flowchart LR
    OBS["Two_Timescale_Observer (T_carc, T_tread, T_flash)"] --> CTRL["FT_VSC_Flash_Power_Ctrl"]
    CTRL --> ACT["Drivetrain_Lag (8 ms)"]
    ACT --> PLANT["WLF_Pacejka_Tire_Plant"]
    PLANT --> V["Veh_Speed_v"]
    PLANT --> W["Wheel_Speed_wr"]
    PLANT --> TC["Temp_Carcass"]
    PLANT --> TT["Temp_Tread"]
    PLANT --> TF["Temp_Flash_Skin"]
    PLANT --> DG["Graining_Damage_D"]
    TT --> SCOPE["Flash_vs_Carcass_Scope"]
    V --> VOUT["v_out"]
    TF --> TFOUT["Tflash_out"]
```

---

## 5. Verified GNU Octave 8.4.0 A/B Verification & Sector Breakdown

All results below come directly from executing `octave-cli --path matlab --eval "run_virtual_test()"` and verifying generated CSVs in [`data/flash_wlf_ab_summary.csv`](../data/flash_wlf_ab_summary.csv) and [`data/flash_wlf_telemetry_trace.csv`](../data/flash_wlf_telemetry_trace.csv).

### 5.1 Overall Stint Comparison & Convergence
| Quantity | Baseline | `FT-VSC` | Delta / Verification |
| :--- | :---: | :---: | :---: |
| Total Distance Covered | $1609.78\text{ m}$ | $1726.07\text{ m}$ | $+116.29\text{ m}$ ($+7.22\%$) |
| Mean Corner-Exit Speed | $59.72\text{ km/h}$ | $73.99\text{ km/h}$ | $+14.27\text{ km/h}$ |
| Mean Effective Tire $\mu$ | $0.842$ | $1.022$ | $+21.3\%$ |
| Peak Asperity Flash Temperature | $164.88\,^\circ\text{C}$ | $143.77\,^\circ\text{C}$ | $-21.11\,^\circ\text{C}$ |
| Final Bulk Carcass Temperature | $99.70\,^\circ\text{C}$ | $103.62\,^\circ\text{C}$ | Healthy thermal core warm-up |
| Time Above Reversion ($>132\,^\circ\text{C}$) | $41.997\text{ s}$ | $24.500\text{ s}$ | $-17.497\text{ s}$ |
| Final Surface Graining Loss | $18.84\%$ | $3.51\%$ | $-15.33\text{ pp}$ |
| Mean Longitudinal Acceleration | $0.316\text{ g}$ | $0.423\text{ g}$ | $+33.7\%$ |
| Grid Convergence ($1\text{ kHz}$ vs $2\text{ kHz}$ Distance) | — | $0.00108\%$ | Numerically converged |

### 5.2 Per-Corner-Exit Sector Progression (`#1`–`#8`)
| Sector | Baseline $T_{\text{flash,pk}}$ | `FT-VSC` $T_{\text{flash,pk}}$ | Baseline $\mu_{\text{eff}}$ | `FT-VSC` $\mu_{\text{eff}}$ | Baseline Grain % | `FT-VSC` Grain % |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **#1** | $157.4\,^\circ\text{C}$ | $137.9\,^\circ\text{C}$ | $0.890$ | $1.016$ | $2.46\%$ | $0.08\%$ |
| **#2** | $164.9\,^\circ\text{C}$ | $141.3\,^\circ\text{C}$ | $0.813$ | $1.001$ | $6.23\%$ | $0.42\%$ |
| **#3** | $158.3\,^\circ\text{C}$ | $140.3\,^\circ\text{C}$ | $0.840$ | $1.035$ | $9.00\%$ | $0.68\%$ |
| **#4** | $152.9\,^\circ\text{C}$ | $142.3\,^\circ\text{C}$ | $0.849$ | $1.031$ | $11.15\%$ | $1.18\%$ |
| **#5** | $155.0\,^\circ\text{C}$ | $143.8\,^\circ\text{C}$ | $0.834$ | $1.020$ | $13.61\%$ | $1.92\%$ |
| **#6** | $150.0\,^\circ\text{C}$ | $141.5\,^\circ\text{C}$ | $0.869$ | $1.044$ | $15.15\%$ | $2.34\%$ |
| **#7** | $151.2\,^\circ\text{C}$ | $142.4\,^\circ\text{C}$ | $0.838$ | $1.025$ | $16.92\%$ | $2.88\%$ |
| **#8** | $151.9\,^\circ\text{C}$ | $142.9\,^\circ\text{C}$ | $0.805$ | $1.001$ | $18.84\%$ | $3.51\%$ |

### 5.3 Honest Scope & Limitations
- While the flash-to-tread-to-carcass thermal cascade and WLF scaling follow Mavros (2018) and Persson & Xu (2025), exact graining degradation coefficients and bulk/flash contact conductances vary strongly across tire compounds, track micro-roughness, and inflation pressure and require empirical rig calibration on a Calspan TIRF flat-track belt or infrared high-speed camera prior to deployment.
- Only [`matlab/run_virtual_test.m`](../matlab/run_virtual_test.m) was numerically executed (GNU Octave 8.4.0); [`simulink/build_and_run_simulink.m`](../simulink/build_and_run_simulink.m) requires a licensed MATLAB/Simulink desktop session to materialize `.slx`.
