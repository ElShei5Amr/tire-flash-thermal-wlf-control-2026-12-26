# Does temperature-aware traction control beat a fixed slip target?

> **Corrected on 27 December 2026.** The first version of this study claimed that a temperature-aware controller covered
> 7.22% more distance. That was wrong.
> [What was wrong](#what-was-wrong-in-the-first-version) is listed below, and the old files are in the git history.

Spinning a tyre heats its surface, and rubber that is too hot grips less. This study compares traction control that holds one fixed slip target
with one that lowers the target when the tyre surface gets hot, over eight corner exits.

## Answer

**By less than 1%, and that gain rests on two curves nobody measured.** Take both away and it is 0.01%.

![Gain](figures/gain.svg)

| Tyre | Fixed slip target | Temperature-aware | Gain |
|---|---|---|---|
| As assumed | 1742.1 m | 1755.4 m | 0.76% |
| Without the grip loss above 142 °C | 1748.5 m | 1765.8 m | 0.99% |
| Without the surface damage above 132 °C | 1742.8 m | 1755.5 m | 0.73% |
| Without either | 1804.5 m | 1804.7 m | 0.01% |

The slip target itself matters far more. For the tyre as assumed the best fixed target is 4.85%, and 10.5% loses 119 m against 5%.

**So the useful next step is a measurement, not a controller:** how does this rubber's grip change with surface temperature?

## How the test was made fair

- Same car, tyre and engine. Both controllers are tuned for each tyre by the same search with the same number of tries (1,200 each).
- The temperature-aware controller may copy the fixed one, so it cannot lose by design.
- Halving the time step changes no gain by more than 0.001 percentage points.

## What was wrong in the first version

1. **The ordinary controller had a bad slip target.** It was fixed at 10.5 to 12.5%. Change only that number to 4.85%, and the **ordinary
   controller wins**: 1731 m against 1726 m. (The new controller was not retuned here. The fair test is the table above.)
2. **The result came from two invented curves,** the ones removed in the table above. Neither has a source.
3. **The "corner-exit speed" gain of 14.27 km/h was not measured at the exit.** The car stopped accelerating after 3.8 s,
   and the speed was read at 6.0 s, after a long braking phase.
4. **The rubber-physics (WLF) part never acted.** The controller's slip target was always set by its other limits.
5. **There is no sign the Simulink model was ever run,** and it could not have worked: its controller block held no code and most of its
   integrators had no input. It has been removed.
6. **One source had a made-up title.**

## What this does not show

- Nothing here is measured. With both curves removed the tyre surface reaches 293 °C, which is not realistic: some
  loss of grip must exist. How much, and from what temperature, is the open question.
- The best possible control was not worked out, so the size of the prize is unknown.
- Both controllers use the strongest slip correction the search allowed.
- The fixed-target controller is given the tyre's true grip when it sets the torque; the temperature-aware one works from its own estimate.
  This favours the ordinary controller, so the gain may be a little larger than shown.

## Where the numbers come from

- **That surface temperature and sliding speed change rubber grip:** Mavros (2018) and Persson and Xu (2025).
- **Assumed, without a source:** the size and temperature of the grip loss and of the damage, the tyre curve, the heat values and the car
  (1280 kg, 490 kW). All are at the top of [`matlab/tyre_model.m`](matlab/tyre_model.m).

## Is it legal in F1?

**No.** Article C9.1.2 of the 2026 technical regulations bans traction control. The driver can still use the lesson: more slip is not more grip on a hot tyre.

## Run it

```matlab
cd matlab
run_study     % about 2 minutes in Octave; writes data/*.csv
tune_study    % only to redo the tuning, over an hour
```

Tested in GNU Octave 11.3. It is written to run in MATLAB R2016b or newer too, but that has not been tried.

## Sources

- Georgios Mavros. *A thermo-frictional tyre model including the effect of flash temperature*. Vehicle System Dynamics 57(5): 721-751 (2018). [10.1080/00423114.2018.1484147](https://doi.org/10.1080/00423114.2018.1484147)
  Used for: flash temperature matters for tyre friction.
- B. N. J. Persson; R. Xu. *Rubber friction: Theory, mechanisms, and challenges*. The Journal of Chemical Physics 163(14): 141001 (2025). [10.1063/5.0293616](https://doi.org/10.1063/5.0293616)
  Used for: rubber friction depends on sliding speed and temperature.
- FIA. *2026 Formula 1 Regulations, Section C: Technical*. Issue 19, 25 June 2026 (2026). [link](https://api.fia.com/system/files/documents/fia_2026_f1_regulations_-_section_c_technical_-_iss_19_-_2026-06-25.pdf)
  Used for: what the rules allow (C9.1.2).
