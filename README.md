# Autonomous Drone Altitude Control under Wind Disturbances

A simulation-based academic project studying PID altitude tracking for a simplified quadcopter vertical-motion model, with mass uncertainty, wind disturbances and actuator saturation.

**Course:** EC380 Control Systems, IIIT Guwahati  
**Original assignment:** October 2026

## Model and controller

The vertical force balance is

```math
m\ddot z=u-mg-c\dot z+d(t)
```

The hover equilibrium is u = mg. The small-signal plant from thrust deviation to altitude deviation is G(s) = 1/(ms² + cs).

| Parameter | Value |
| --- | --- |
| Nominal mass | 1.2 kg |
| Tested masses | 0.96, 1.20, 1.44 kg |
| Vertical drag | 0.2 N s/m |
| Gravity | 9.81 m/s² |
| Reference altitude | 2 m |
| Tested downward disturbance | 1.5 N |
| Applied thrust limits | 0 to 2mg |
| PID gains (Kp, Ki, Kd) | 80, 4.5, 20 (SI units) |
| Integration | Forward Euler, 1 ms step, 10 s horizon |

The controller combines nominal hover feed-forward, proportional tracking feedback, integral correction and derivative feedback on measured vertical velocity. Conditional integration prevents the integral term from growing in the direction of actuator saturation.

## Stability analysis

The unsaturated linear closed-loop characteristic polynomial is

```math
ms^3+(c+K_d)s^2+K_ps+K_i.
```

All coefficients are positive and the cubic Routh–Hurwitz inequality is satisfied throughout the specified mass range: (c + Kd)Kp = 1616 > mKi, whose largest value is 6.48. This establishes asymptotic stability of the unsaturated linear model, not global stability of the nonlinear saturated system.

## Results

### Nominal step response

| Metric | Requirement | Reported simulation |
| --- | --- | --- |
| Peak overshoot | below 5% | 0.586% |
| Settling time (2% band) | below 2 s | 0.957 s |
| Absolute tracking error at 10 s | below 0.05 m | 0.0075 m |
| Maximum applied thrust | at most 23.544 N | 23.544 N |

### Mass uncertainty and persistent wind

| Mass (kg) | Overshoot (%) | Settling (s) | Error at 10 s (m) | Maximum error after persistent wind begins (m) |
| ---: | ---: | ---: | ---: | ---: |
| 0.96 | 1.960 | 0.934 | 0.0250 | 0.0373 |
| 1.20 | 0.586 | 0.957 | 0.0075 | 0.0111 |
| 1.44 | 0.000 | 0.996 | 0.0100 | 0.0325 |

The first three performance metrics are for no-wind step tests; the final column is from a separate test with a sustained downward force of 1.5 N beginning at 3 s. The pulse-wind test (3–4 s) gave a maximum deviation from the nominal trajectory of 0.0182 m over 3–6 s.

These are simulation results from the original report. An independent AI-assisted numerical cross-check of the forward-Euler recurrence reproduced the listed mass and persistent-wind results and pulse deviation to the reported precision. The MATLAB script itself has not yet been rerun during portfolio preparation. See [results notes](results/README.md).

## Reproduce

Open the repository folder in MATLAB and run `run_simulation` in a writable working directory. No Control System Toolbox is required; the MATLAB release must support local functions in scripts.

The script prints numerical metrics and saves six PNG figures covering nominal tracking, wind disturbance, command changes, mass uncertainty, persistent wind and saturation. The aggressive 2 → 5 → 2 m command is an additional stress test, not the nominal design requirement.

## Repository structure

```text
.
├── README.md
├── run_simulation.m
└── results/
    ├── README.md
    ├── mass_uncertainty.csv
    └── persistent_wind.csv
```

## Scope and limitations

- Only vertical motion is modelled; no physical drone was built or flown.
- Attitude dynamics, rotor response, sensor noise and delays are not included.
- The 10 s tracking error is not a measured infinite-time steady-state error.
- The disturbance tests are a finite set of cases, not a guarantee against arbitrary bounded disturbances.
- Potential extensions include derivative filtering, time-step convergence checks and sensitivity analysis under measurement noise.

## Academic provenance

This work originated as an EC380 course assignment completed with AI assistance. The MATLAB code was extracted from the archived October 2026 assignment report; page headers and an extracted line wrap were removed without intentional changes to the numerical algorithm. Repository documentation, CSV transcription and the independent numerical cross-check were prepared with AI assistance. The full report and instructor materials are not redistributed here. Review publication permissions and run the script locally before making this repository public.
