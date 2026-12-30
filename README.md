
# Project 01: Intelligent DC Motor Speed Control

**Engineering Portfolio 2027**  
Control system modeling, benchmarking, and physical validation of a DC motor speed controller using both **MATLAB scripts** and **Simulink / Simscape**.

---

## Overview
This project designs and validates a closed-loop DC motor speed controller that tracks a **150 rad/s** reference step (`t = 0.1 s`), stays within **±24 V** actuator saturation limits, rejects a **0.5 N·m** load disturbance (`t = 1.0 s`), and maintains stability under parameter variations (**+25% $R_a$**, **+50% $J$**).

## Motor Parameters
| Parameter | Symbol | Value |
| :--- | :---: | :--- |
| Armature Resistance | $R_a$ | $1.2\ \Omega$ |
| Armature Inductance | $L_a$ | $0.005\ \text{H}$ |
| Torque / Back-EMF Constant | $K_t, K_e$ | $0.08\ \text{N}\cdot\text{m/A}$ |
| Rotor Inertia | $J$ | $0.002\ \text{kg}\cdot\text{m}^2$ |
| Viscous Damping | $B$ | $0.0005\ \text{N}\cdot\text{m/(rad/s)}$ |

## Control Strategy & Key Results
Comparing a baseline PID controller (`1_Basic_PID`) against an intelligent PID architecture with **Anti-Windup** and **Feedforward** control:
* **Rise Time:** ~`0.21 s` (10% → 90%)
* **Overshoot Reduction:** ~`96%` reduction compared to the basic saturated PID (~`47.5%` peak overshoot down to ~`1.8%` / `~152–153 rad/s`)
* **Settling:** Cleanly settles at `150 rad/s` around `t ≈ 0.40 s`
* **Physical Validation:** Simulink/Simscape model (`dc_motor_simscape.slx`) using **clamping anti-windup** and `±24 V` saturation matches the MATLAB script dynamics.

## Repository Contents
* `project01_fresh.m` — Mathematical modeling, control loop simulation, and benchmarking script
* `Robustness test.m` — Parameter variation robustness test (`+25% R_a`, `+50% J`)
* `dc_motor_simscape.slx` — Physical Simscape model with closed-loop PID control
* `results_comparison.png` — Controller response comparison plot
* `bode_stability_margin.png` — Frequency-domain Bode stability margin analysis
* `simscape_schematic.png` — Wired Simscape / Simulink block diagram
* `simscape_scope.png` — Closed-loop Simscape speed response (`150 rad/s`)

## How to Run
1. Open MATLAB and navigate to this folder.
2. Run `project01_fresh.m` to generate the script-based plots and metrics.
3. Open `dc_motor_simscape.slx` in Simulink and click **Run** (Stop Time: `2.0 s`), then open the **Scope** block to view the physical simulation output.
