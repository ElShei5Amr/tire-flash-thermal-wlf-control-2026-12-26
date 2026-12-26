# Tire Micro-Asperity Flash-Thermal & WLF Viscoelastic Slip Control (`FT-VSC`)

> [!IMPORTANT]
> **Numerical Execution & Model Scope:** All virtual physics A/B simulations and CSV telemetry traces in [`matlab/run_virtual_test.m`](matlab/run_virtual_test.m) were executed and verified in **GNU Octave 8.4.0**. The companion script [`simulink/build_and_run_simulink.m`](simulink/build_and_run_simulink.m) programmatically constructs the MATLAB/Simulink block diagram (`tire_flash_wlf_model.slx`) using Simulink APIs (`new_system`, `add_block`, `add_line`) for proprietary MATLAB/Simulink environments and was not executed in headless Simulink on Linux.

## Simple Summary

- **The Problem:** Conventional traction control regulates wheel slip against slow bulk carcass temperature sensors or fixed slip targets ($10\text{–}12\%$). Under heavy corner-exit acceleration, low rubber thermal conductivity traps frictional heat inside the top $0.2\text{ mm}$ micro-asperity contact skin, spiking flash temperature past $164\,^\circ\text{C}$ ($> 132\,^\circ\text{C}$ reversion cliff) and causing $18.84\%$ irreversible surface graining loss before an infrared or carcass sensor even notices.
- **The Hypothesis:** By decoupling tire heat into a three-timescale thermal network—ultra-fast asperity flash skin ($C_{\text{flash}} = 14\text{ J/K}$), intermediate tread belt ($C_{\text{tread}} = 1650\text{ J/K}$), and slow bulk carcass ($C_{\text{carc}} = 4200\text{ J/K}$)—and driving grip through Williams-Landel-Ferry (WLF) viscoelastic frequency-temperature shifting, a controller can warm the bulk carcass *faster* while strictly bounding asperity flash power at the surface.
- **The Fix:** **Flash-Power-Bounded WLF Viscoelastic Slip Control (`FT-VSC`)** runs an embedded 3-node thermal observer and caps combined longitudinal/lateral slip velocity so surface dissipation stays below the flash reversion conduction budget, riding the true WLF optimal slip peak rather than fixed mechanical slip.
- **The Result:** Across an 8-sector, $48.0\text{ s}$ cool-start ($55\,^\circ\text{C}$ carcass) corner-exit attack stint in GNU Octave 8.4.0, `FT-VSC` cuts peak asperity flash temperature by **$21.11\,^\circ\text{C}$** ($164.88\,^\circ\text{C} \to 143.77\,^\circ\text{C}$), reduces irreversible surface graining loss from **$18.84\% \to 3.51\%$**, boosts mean effective $\mu$ by **$+21.3\%$** ($0.842 \to 1.022$), increases mean corner-exit speed by **$+14.27\text{ km/h}$**, and covers **$+116.29\text{ m}$ ($+7.22\%$)** more distance while bringing final bulk carcass temperature into its ideal operating window ($103.62\,^\circ\text{C}$ vs $99.70\,^\circ\text{C}$).

---

## Verified GNU Octave 8.4.0 A/B Summary

| Metric (8-Corner Exit Attack Stint, $48.0\text{ s}$) | Baseline Fixed-Slip TC | `FT-VSC` (Flash-Bounded WLF) | Verified Delta |
| :--- | :---: | :---: | :---: |
| **Total Distance Covered** | $1609.78\text{ m}$ | **$1726.07\text{ m}$** | **$+116.29\text{ m}$ ($+7.22\%$)** |
| **Mean Corner-Exit Speed** | $59.72\text{ km/h}$ | **$73.99\text{ km/h}$** | **$+14.27\text{ km/h}$** |
| **Mean Effective Tire $\mu$** | $0.842$ | **$1.022$** | **$+21.3\%$** |
| **Mean Longitudinal Acceleration** | $0.316\text{ g}$ | **$0.423\text{ g}$** | **$+33.7\%$** |
| **Peak Asperity Flash Temp ($T_{\text{flash}}$)** | $164.88\,^\circ\text{C}$ | **$143.77\,^\circ\text{C}$** | **$-21.11\,^\circ\text{C}$** |
| **Final Bulk Carcass Temp ($T_{\text{carc}}$)** | $99.70\,^\circ\text{C}$ | **$103.62\,^\circ\text{C}$** | **$+3.92\,^\circ\text{C}$ (warmer core)** |
| **Time Above Reversion ($>132\,^\circ\text{C}$)** | $41.997\text{ s}$ | **$24.500\text{ s}$** | **$-17.497\text{ s}$ ($-41.7\%$)** |
| **Final Surface Graining Loss ($D_{\text{grain}}$)** | $18.84\%$ | **$3.51\%$** | **$-15.33\text{ pp}$** |
| **Step-Size Convergence ($1\text{ kHz}$ vs $2\text{ kHz}$)** | — | $0.00108\%$ | $< 0.01\%$ verified |

---

## Repository Structure

```text
tire-flash-thermal-wlf-control-2026-12-26/
├── README.md
├── docs/
│   └── ANALYSIS_REPORT.md        # Full physics derivation, WLF theory & sector breakdown
├── matlab/
│   └── run_virtual_test.m        # 3-timescale ODE simulation + CSV exporter (Octave/MATLAB)
├── simulink/
│   └── build_and_run_simulink.m  # Programmatic Simulink builder (tire_flash_wlf_model.slx)
└── data/
    ├── flash_wlf_ab_summary.csv      # Machine-readable A/B KPI table
    └── flash_wlf_telemetry_trace.csv # Full 48.0 s coupled flash/tread/carcass trace (2400 pts)
```

---

## Quick Start

### GNU Octave (Verified on 8.4.0)
```bash
octave-cli --path matlab --eval "run_virtual_test()"
```

### MATLAB & Simulink
```matlab
addpath('matlab');
run_virtual_test();          % Runs A/B verification & writes data/*.csv
cd('simulink');
build_and_run_simulink();    % Builds tire_flash_wlf_model.slx
```

---

## Literature Sources

1. **Mavros, G. (2018).** *A thermo-frictional tyre model including the effect of flash temperature.* Vehicle System Dynamics, 57(5), 721–751. DOI: [10.1080/00423114.2018.1484147](https://doi.org/10.1080/00423114.2018.1484147) | [Loughborough University PDF](https://repository.lboro.ac.uk/articles/A_thermo-frictional_tyre_model_including_the_effect_of_flash_temperature/9224234/files/16803722.pdf)
2. **Persson, B. N. J., & Xu, R. (2025).** *Rubber friction: Theory, mechanisms, and challenges.* Journal of Chemical Physics 163(14), 141001. [arXiv:2507.18782v2](https://arxiv.org/html/2507.18782v2) | [AIP J. Chem. Phys.](https://pubs.aip.org/aip/jcp/article/163/14/141001/3366813/Rubber-friction-Theory-mechanisms-and-challenges)
3. **Extended Thermo-Viscoelastic Pacejka Tire Modeling:** [arXiv:2305.18422 PDF](https://arxiv.org/pdf/2305.18422) and FSAE TTC / Calspan TIRF parameterization workflow: [magic-formula-tyre-tool](https://github.com/teasit/magic-formula-tyre-tool)

See [`docs/ANALYSIS_REPORT.md`](docs/ANALYSIS_REPORT.md) for complete governing equations, explicit parameter provenance, Simulink topology, and sector-by-sector verification.
