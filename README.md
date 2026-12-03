# Lyapunov-Based Nonlinear Control of a P4 Hybrid Electric Vehicle

ME 7673 — Advanced Mechanical System Control  
Chase Cooper  
Final Project

## Overview

For this project, I looked at how a hybrid-electric vehicle could regulate its speed and battery state of charge (SOC) using nonlinear feedback control. The vehicle is represented by a P4 configuration, where the engine and electric motor provide power through separate axles. I used the motor to regulate battery SOC and the engine's equivalent wheel force to handle the remaining demand for vehicle speed.

The main comparison is between a Lyapunov-based controller with proportional speed feedback and a second controller that adds integral action. I wanted to see how much the integral term would help when the vehicle encounters extra resistance for an extended period, rather than just when it is returning to a reference speed from an initial error.

This work grew out of my midterm proposal on SOC regulation and torque allocation in a P4 hybrid. That proposal also discussed ECMS and drive-cycle testing. I narrowed the final project to the nonlinear equations, stability analysis, and a controlled comparison of two feedback designs. The simulations were carried out in MATLAB using a reduced-order model with parameters taken from a MathWorks P4 HEV reference example. The controllers were not installed in the complete Simulink reference vehicle, and I did not perform the proposed ECMS comparison.

## Model and assumptions

I modeled the vehicle with two main states: longitudinal speed, $v$, and battery SOC, $z$. The proportional controller uses $x=[v\;z]^T$. For the integral controller, I added a third state, $\xi$, representing accumulated speed error:

```math
\dot{\xi}=v-v_{\mathrm{ref}}
```

The longitudinal equation comes from the forces acting on the vehicle:

```math
\dot{v}=\frac{F_{e,\mathrm{act}}+F_m-k_dv^2-F_{\mathrm{roll}}-F_d}{m}
```

Here, $F_{e,\mathrm{act}}$ is the engine-equivalent force at the wheels, $F_m$ is the motor-equivalent wheel force, $k_dv^2$ represents aerodynamic drag, $F_{\mathrm{roll}}$ is rolling resistance, and $F_d$ is an added resistance disturbance. The engine force in this equation is not the engine's crankshaft torque. The electric axle is approximated by

```math
\begin{aligned}
\omega_m &= \frac{i_m v}{r_w} \\
F_m &= \frac{\eta_d i_m T_m}{r_w}
\end{aligned}
```

For the battery, I used an open-circuit voltage and internal resistance that vary with SOC. With positive battery current defined as discharge, the electrical model is

```math
\begin{aligned}
P_{\mathrm{bat}} &= V_{\mathrm{oc}}(z) I_b - R(z) I_b^2 \\
\dot z &= -\frac{I_b}{Q}
\end{aligned}
```

The current used during simulation is calculated from the battery-power equation as

```math
I_b=\frac{2P_{\mathrm{bat}}}{V_{\mathrm{oc}}(z)+\sqrt{V_{\mathrm{oc}}^2(z)-4R(z)P_{\mathrm{bat}}}}
```

The model is nonlinear because aerodynamic drag depends on the square of velocity and because battery voltage, resistance, and current are coupled to SOC and power. I retained these relationships in the MATLAB simulations rather than replacing them with a fully linearized plant.

The main values used in the model are listed below.

| Parameter | Value |
|:--|:--|
| Vehicle mass | 1,623 kg |
| Aerodynamic coefficient, $k_d$ | 0.31979 N·s²/m² |
| Rolling resistance | 159.22 N |
| Wheel radius | 0.327 m |
| Electric-axle reduction ratio | 3.32 |
| Differential efficiency | 0.98 |
| Battery capacity | 5.3 Ah (19,080 C) |
| Battery open-circuit voltage at 60% SOC | 272.952 V |
| Battery resistance at 60% SOC | 0.05460 Ω |
| Reference speed | 20 m/s |
| Reference SOC | 60% |
| Controller gains | $k_v=0.1$, $k_i=0.01$, $k_z=0.01$ |
| Lyapunov SOC weight | $\alpha=100$ |

To keep the project focused on nonlinear control, I assumed straight-line motion, constant rolling resistance, a fixed wheel radius, and an approximate constant motor efficiency. The model does not include battery temperature as a state or detailed engine and gear-shift transients. These simplifications are important when interpreting the results.


## State definitions, initial conditions, and controller inputs

This project uses **two physical plant states**: speed $v$ in m/s and battery SOC $z$ as a fraction from 0 to 1. The proportional closed-loop model uses $x_P=[v\;z]^T$. The integral controller augments the same plant with a **controller memory state** $\xi$, so its complete closed-loop state is $x_I=[v\;z\;\xi]^T$. The engine-equivalent wheel force, motor wheel force/torque, and battery current are control commands or algebraic quantities in this reduced-order formulation; they are not additional dynamic states. The disturbance $F_d$ is an imposed external input, not a state.

**Do not confuse the initial condition with the desired equilibrium:**

| Quantity | Proportional final run | Integral final run | Desired reference |
|:--|:--|:--|:--|
| Vehicle speed | $v(0)=18$ m/s | $v(0)=18$ m/s | $v_{\mathrm{ref}}=20$ m/s |
| SOC | $z(0)=0.55$ | $z(0)=0.55$ | $z_{\mathrm{ref}}=0.60$ |
| Integral state | Not present | $\xi(0)=0$ | ξ* = 0 (no disturbance); ξ* = −Fd/(mki) (constant resistance) |

The initial tracking errors for **all four matched scenarios** are $e_v(0)=-2$ m/s and $e_z(0)=-0.05$. Under feasible inputs, before a disturbance acts, these give $\dot v(0)=+0.2$ m/s², $\dot z(0)=+0.0005$ s⁻¹, and for the integral case $\dot\xi(0)=-2$ m/s. A state being initially zero does **not** imply its derivative is zero. The separate larger-initial-error experiment uses $v(0)=15$ m/s and $z(0)=0.40$; it is **not** one of the four matched runs.

In the final four-case comparison, $F_d$ equals either 200 or 1,000 N only over $100\le t<200$ s, and zero otherwise. All inputs/limits, numeric gains, and the constant reference values must be interpreted under this protocol.

## Equilibrium and controller design

The reference operating point is 20 m/s and 60% SOC. Without an added resistance disturbance, the motor torque is zero at the nominal equilibrium, and the engine-equivalent wheel force balances drag and rolling resistance:



```math
\begin{aligned}
T_{m,\mathrm{eq}} &= 0 \\
F_{e,\mathrm{eq}} &= k_d(20)^2 + F_{\mathrm{roll}} \approx 287.13\,\mathrm{N}
\end{aligned}
```


The open-loop linearization gives approximate eigenvalues of $-0.0079$ and $0$. This indicates a decaying velocity perturbation but a neutral SOC direction. The open-loop equilibrium therefore cannot be called asymptotically stable based on that linearization.

I defined the tracking errors as $e_v=v-v_{\mathrm{ref}}$ and $e_z=z-z_{\mathrm{ref}}$. The battery controller requests current based on the SOC error and then converts that request into battery power:

```math
\begin{aligned}
I_{\mathrm{cmd}} &= Q k_z e_z \\
P_{\mathrm{cmd}} &= V_{\mathrm{oc}}(z) I_{\mathrm{cmd}} - R(z) I_{\mathrm{cmd}}^2
\end{aligned}
```

If the motor and battery can deliver the requested power, the SOC error follows $\dot e_z=-k_z e_z$. Both speed controllers use this same SOC law, so the comparison isolates the effect of adding integral action to speed regulation.

### Error dynamics and what the Lyapunov proof actually assumes

Let $\Delta F_e=F_{e,\mathrm{act}}-F_{e,\mathrm{cmd}}$ denote any engine-force mismatch from a modeled limit and define $\varepsilon_z=\dot e_z+k_z e_z$ for any failure to achieve the ideal SOC current command. Inserting the proportional force command into the plant and subtracting the constant speed reference gives

```math
\begin{aligned}
\dot e_v &= -k_v e_v+\frac{\Delta F_e-F_d}{m} \\
\dot e_z &= -k_z e_z+\varepsilon_z
\end{aligned}
```

Thus the familiar $\dot e_v=-k_v e_v$ and $\dot e_z=-k_z e_z$ are **ideal closed-loop error equations**, not identities for every constrained and disturbed run. In particular, $\dot v<0$ means the vehicle is decelerating; it is **not** the same thing as a negative Lyapunov derivative $\dot V<0$. These are distinct derivatives.

### Proportional Lyapunov controller

For the original controller, the engine-equivalent force command is

```math
F_{e,\mathrm{cmd}}=k_dv^2+F_{\mathrm{roll}}-F_m-mk_v e_v
```

The first terms compensate for the modeled road load and motor contribution, while the last term corrects speed error. Without a disturbance or active actuator limits, the speed error follows $\dot e_v=-k_v e_v$. Together with the ideal SOC response, this gives a straightforward Lyapunov candidate:

```math
V=\frac{1}{2}e_v^2+\frac{\alpha}{2}e_z^2
```

Its derivative under the ideal feedback dynamics is

```math
\dot V=-k_v e_v^2-\alpha k_z e_z^2<0 \quad \text{for } (e_v,e_z)\neq(0,0)
```

With positive gains, the derivative is negative definite. This supports asymptotic convergence where the requested inputs can actually be achieved. Under a disturbance or engine-force saturation, the derivative instead includes a force-error term:

```math
\begin{aligned}
\dot V &= -k_v e_v^2-\alpha k_z e_z^2+\frac{e_v}{m}(\Delta F_e-F_d) \\
\Delta F_e &= F_{e,\mathrm{act}}-F_{e,\mathrm{cmd}}
\end{aligned}
```

This expression also assumes that the intended SOC response is achievable. A battery or motor limitation would introduce an additional SOC-error term. For that reason, I do not treat the ideal Lyapunov result as a proof of stability under all physical constraints.

### Controller with integral action

The second controller adds the integral of speed error to the force command:

```math
\begin{aligned}
\dot\xi &= e_v \\
F_{e,\mathrm{cmd}} &= k_dv^2+F_{\mathrm{roll}}-F_m-mk_v e_v-mk_i\xi
\end{aligned}
```

This term is intended to compensate for a resistance that remains applied over time. For a constant $F_d$, the integral state has a shifted equilibrium, $\xi^{\ast}=-F_d/(mk_i)$. Defining $\widetilde{\xi}=\xi-\xi^{\ast}$ gives the augmented Lyapunov function

```math
V_a=\frac{1}{2}e_v^2+\frac{k_i}{2}\widetilde\xi^2
+\frac{\alpha}{2}e_z^2
```

Under the same feasible-input assumptions, the cross terms between speed error and integral error cancel, leaving

```math
\dot V_a=-k_v e_v^2-\alpha k_z e_z^2\leq0
```

This derivative is negative semidefinite rather than negative definite. However, LaSalle's invariance principle supports convergence to the shifted equilibrium for a constant disturbance: if both speed and SOC error remain zero, the integral error must also be zero for the state to remain there.

For clarity, with a constant disturbance and feasible inputs, the shifted variables satisfy

```math
\begin{aligned}
\dot e_v &= -k_v e_v-k_i\widetilde\xi \\
\dot{\widetilde\xi} &= e_v \\
\dot e_z &= -k_z e_z
\end{aligned}
```

Differentiation of $V_a$ gives $\dot V_a=e_v(-k_v e_v-k_i\widetilde\xi)+k_i\widetilde\xi e_v+\alpha e_z(-k_z e_z)$, so the cross terms cancel. When $\dot V_a=0$, the speed and SOC errors are zero; if $\widetilde\xi\ne0$, the speed error derivative is nonzero, so that state cannot remain in the zero-derivative set. This is the required invariant-set reasoning behind LaSalle for the constant-load idealization. At $t=100$ and $t=200$ s, the disturbance and equilibrium shift: the Lyapunov candidate is defined piecewise, while the physical states remain continuous. The piecewise derivative **does not** prove a common decreasing Lyapunov function for arbitrary switching or saturation.

I used $k_v=0.1$ and $k_z=0.01$, which correspond to ideal first-order speed and SOC error time constants of 10 s and 100 s, respectively. With $k_i=0.01$, the ideal speed/integral subsystem has characteristic polynomial $s^2+0.1s+0.01$. These gain choices give a stable nominal error system, although the practical response still depends on the nonlinear plant and input feasibility.

## Simulation setup

To compare the controllers fairly, I ran them with the same vehicle parameters, starting conditions, and disturbance timing. Both started at 18 m/s and 55% SOC and targeted 20 m/s and 60% SOC. The simulations covered 400 s, with results evaluated on a 1 s output grid. Additional resistance was applied between 100 s and 200 s. I used 200 N for the standard case and 1,000 N for the more demanding case.

The motor command was limited using the reference torque-speed envelope. For the engine, I used an approximate available wheel-force envelope based on a locked drivetrain in sixth gear, with a 1.50 gear ratio, transmission efficiency of 0.90, differential ratio of 3.32, and differential efficiency of 0.98. At 20 m/s, this gives an approximate engine-equivalent wheel-force limit of 2,350.65 N. This approximation covers 10–30 m/s and does not model actual automatic shifting.

The battery electrical dynamics are included, but the reduced-order code does not apply every SOC-dependent battery protection limit in the full reference model. Consequently, the stability analysis is conditional on the controller commands remaining feasible.

## Results and discussion

The table summarizes the four matched runs. Speed RMSE is calculated over the full simulation, including the initial response and the disturbance interval.

| Metric | Proportional, 200 N | Integral, 200 N | Proportional, 1,000 N | Integral, 1,000 N |
|:--|--:|--:|--:|--:|
| Speed RMSE (m/s) | 0.6292 | 0.3044 | 2.9287 | 1.0011 |
| Maximum speed error (m/s) | 2.0000 | 2.0000 | 6.1611 | 3.3729 |
| Final SOC (%) | 59.9084 | 59.9084 | 59.9084 | 59.9084 |
| Maximum motor torque magnitude (N·m) | 15.711 | 15.711 | 15.711 | 15.711 |
| Maximum engine-equivalent wheel force (N) | 743.75 | 743.75 | 1,259.91 | 1,607.66 |
| Engine-force saturation samples | 0 | 0 | 0 | 0 |

The integral controller lowered speed RMSE by **51.63%** in the 200 N case and **65.82%** in the 1,000 N case. The improvement was most noticeable while the added resistance remained in place: the integral term reduced the sustained speed offset that the proportional controller could not fully remove. The main tradeoff was a larger temporary speed overshoot when the resistance was removed. The final SOC values were essentially identical because the controllers shared the same battery control law.

Velocity response with 200 N resistance:

![Speed comparison with 200 N resistance](figures/standard_velocity.png)

Velocity response with 1,000 N resistance:

![Speed comparison with 1000 N resistance](figures/stress_velocity.png)

The engine-force plot below compares the requested force, applied force, and approximate limit in the integral controller's stronger-disturbance run.

![Engine force and approximate constraint](figures/engine_force_stress.png)

In the runs shown here, requested and applied engine force overlapped, and no engine-force saturation occurred. This means the tests do not demonstrate what happens if the controller reaches that limit or experiences integral windup.

### Lyapunov response

For the proportional controller, the analytical Lyapunov derivative became positive at 76 of the 401 sampled times in the standard disturbed case. This does not contradict the ideal stability proof, because the extra resistance adds a term to the derivative that is not present in the disturbance-free analysis.

![Proportional controller Lyapunov function](figures/original_lyapunov.png)

![Proportional controller Lyapunov derivative](figures/original_lyapunov_derivative.png)

The integral controller's ideal analytical derivative remained nonpositive within each constant-disturbance interval. The shifted equilibrium of the integral state changes when resistance is applied at 100 s and removed at 200 s, so the Lyapunov function can jump at those times even though the physical states are continuous. Its derivative result should therefore be understood as piecewise, not as a claim of one continuously decreasing function through both switches.

![Integral controller augmented Lyapunov function](figures/integral_augmented_lyapunov.png)

![Integral controller piecewise Lyapunov derivative](figures/integral_lyapunov_derivative.png)

### Larger initial-error test

I also ran the standalone proportional controller without an added resistance disturbance, starting farther from the target: 15 m/s and 40% SOC. After 400 s, speed reached 19.9988 m/s and SOC reached 59.6337%. The Lyapunov candidate fell from 14.500000 to 0.000672. The maximum motor torque magnitude was 74.295 N·m, with no reported motor torque-limit violations and a minimum torque margin of 107.967 N·m.

![Larger initial-error simulation results](figures/Large_Initial_Error_Overview.png)

![Motor torque envelope in the larger-error test](figures/Large_Initial_Error_Motor_Constraints.png)

This last test is separate from the matched four-run comparison. It does not use the fixed-sixth-gear engine-force cap included in the main comparison.

## Repository file inventory and role of each script

### Final Repository Organization

```text
ME7673-LyapunovP4-Final/
│
├── README.md
├── P4_Constrained_Lyapunov.m
├── P4_Baseline_Parameters.m
│
├── P4_Battery_Constraints.mat
├── P4_Battery_Maps.mat
├── P4_Constrained_Results.mat
├── P4_Engine_Constraint_Scenario.mat
├── P4_Final_Summary.mat
├── P4_Integral_Results.mat
├── P4_Large_Initial_Error_Results.mat
│
├── Supporting/
│   ├── P4_Battery_Constraints.m
│   ├── P4_Lyapunov_ClosedLoop.m
│   ├── P4_Lyapunov_Integral.m
│   └── P4_Nonlinear_Model.m
│
└── figures/
    └── Nine PNG simulation figures
```

The main simulation and all required MAT-files remain in the repository's main folder. Supporting MATLAB scripts are organized separately in `Supporting/`, while the figures are stored in `figures/`.

**The authoritative final experiment is `P4_Constrained_Lyapunov.m`.** The other scripts are included to document parameter extraction, modeling decisions, and earlier investigations. Their outputs and initial conditions must not be silently substituted for the final matched results.

| MATLAB script | Purpose | Inputs / outputs | Status |
|:--|:--|:--|:--|
| **`P4_Constrained_Lyapunov.m`** | Simulates the proportional and integral controllers under matched 200 N and 1,000 N disturbances, samples the results, computes force constraints/RMSE, and evaluates analytical Lyapunov derivatives. | Reads `P4_Integral_Results.mat` (including parameter structure `p`) and `P4_Engine_Constraint_Scenario.mat`; writes `P4_Constrained_Results.mat` and `P4_Final_Summary.mat`. | **Final comparison; run this first.** |
| `P4_Baseline_Parameters.m` | Sets vehicle mass, drag inputs, wheel/drivetrain parameters, motor torque-speed lookups, and a **nominal** `SOC0=0.60` for early studies. | Produces workspace variables used by supporting scripts. `SOC0` is **not** the 55% start of the final comparison. | Supporting calibration. |
| `Supporting/P4_Nonlinear_Model.m` | Evaluates model coefficients, nominal equilibrium, local linearization, battery relationships, and feasibility checks. | Uses `P4_Baseline_Parameters.m` and `P4_Battery_Maps.mat`; displays diagnostics. | Supporting modeling. |
| `Supporting/P4_Lyapunov_ClosedLoop.m` | Earlier proportional-feedback and motor-envelope study, using 15 m/s and 40% SOC initially and no added resistance. | Uses baseline parameters and `P4_Battery_Maps.mat`; produces plots and printed metrics. | **Separate experiment**, not final four-case comparison. |
| `Supporting/P4_Lyapunov_Integral.m` | Earlier integral-controller development, controller gains, and data snapshot. | Uses baseline parameters and battery maps; writes `P4_Integral_Results.mat`, including `p`. | Supporting development. **Do not rerun before the final experiment unless you intend to update `p`.** |
| `Supporting/P4_Battery_Constraints.m` | Explores SOC-scaled battery charge/discharge limits and saves an associated lookup/data snapshot. These complete constraints are **not** enforced in the final four-case model. | Writes `P4_Battery_Constraints.mat` and plots limits. | Supporting exploratory study. |

**Saved MATLAB data files (MATLAB `.mat` extension):**

| Data file | Interpretation / role |
|:--|:--|
| `P4_Integral_Results.mat` | **Required main input.** Archived integral-development results and calibrated parameter structure `p`, including battery/motor maps and gains. |
| `P4_Engine_Constraint_Scenario.mat` | **Required main input.** Approximate locked-sixth-gear force envelope used for engine-force clipping. |
| `P4_Constrained_Results.mat` | **Main output.** Time histories from the four matched simulations. |
| `P4_Final_Summary.mat` | **Main output.** Performance table and sampled analytical Lyapunov derivative arrays. |
| `P4_Battery_Maps.mat` | SOC-dependent voltage and resistance calibration used by supporting model scripts; analogous data are embedded in saved `p`. |
| `P4_Battery_Constraints.mat` | Exploratory battery constraint lookup; not automatically enforced in the final experiment. |
| `P4_Large_Initial_Error_Results.mat` | Separate large-initial-error experiment archive; not an input to the final comparison. |

The `figures/` folder contains the report images referenced above. If extra experimental scripts or archived MAT-files are present in your local checkout, identify them as **development artifacts** before interpreting their numerical results. GitHub Desktop tracks the original repository folder; reorganizing or deleting files should only happen after verifying which scripts load them.

The main MATLAB script generates and exports all seven principal simulation figures as 300-dpi PNG files using `exportgraphics`. These figures are saved in the `figures/` folder. Running the script regenerates the figures alongside the updated simulation results. The saved figures should be inspected to confirm that the numerical results and graphical outputs are consistent.

## Running the MATLAB files



The simulations were developed using MATLAB R2026b. The main comparison uses a reduced-order nonlinear P4 hybrid-electric vehicle model and does not require the complete Simulink vehicle model to be opened.

### Main Controller Comparison

Download or clone the repository and set MATLAB's Current Folder to the main repository directory containing `README.md` and `P4_Constrained_Lyapunov.m`.

Run the following command:

```matlab
run('P4_Constrained_Lyapunov.m')
```

The main script loads `P4_Integral_Results.mat` and `P4_Engine_Constraint_Scenario.mat`, performs four controller/disturbance simulations, calculates performance metrics, and saves the numerical results in `P4_Constrained_Results.mat` and `P4_Final_Summary.mat`.

The script also exports seven principal simulation figures to the `figures/` folder.

The previously recorded velocity RMSE values are approximately 0.6292, 0.3044, 2.9287, and 1.0011 m/s for the four comparison cases.

### Supporting MATLAB Scripts

Four supporting scripts are located inside the `Supporting/` folder. These document the nonlinear vehicle model, earlier controller investigations, battery constraints, and the larger-initial-error experiment.

To access these scripts while keeping the main repository directory as MATLAB's Current Folder, use:

```matlab
addpath(fullfile(pwd,'Supporting'));
```

You can then run individual supporting scripts by name, for example:

```matlab
run('P4_Nonlinear_Model.m')
```

The supporting scripts use baseline parameters and MAT-files stored in the main repository folder.

**Important:** Running `P4_Lyapunov_Integral.m` overwrites `P4_Integral_Results.mat`, which contains parameters required by the main comparison. Therefore, the supporting integral-controller script should not be rerun before the final comparison unless its saved outputs are intentionally being regenerated.

### Additional Simulation Figures

The separate larger-initial-error experiment is implemented in `Supporting/P4_Lyapunov_ClosedLoop.m`. It begins at 15 m/s and 40% SOC and generates a four-panel simulation overview and a motor torque constraint verification plot.

The two corresponding PNG figures are already included in `figures/`, along with the seven principal comparison figures.

The repository's organized folder structure has been reviewed, but the final MATLAB execution test has been postponed.


## Limitations and next steps

The results show an improvement in disturbance rejection for the two resistance levels tested in this reduced-order model. They do not establish global stability with active force saturation, battery protection limits, uncertain vehicle parameters, or arbitrary drive cycles. A more complete follow-up would apply the controller to the full Simulink P4 plant, include detailed powertrain limits and gear shifting, and compare its performance with ECMS under representative drive cycles.

## References

1. H. K. Khalil, *Nonlinear Systems*, 3rd ed., Prentice Hall, 2002.
2. Y. Li et al., “Energy management of a parallel hybrid electric vehicle based on Lyapunov algorithm,” *eTransportation*, vol. 13, 2022.
3. Z. Chen et al., “A survey on key techniques and development perspectives of equivalent consumption minimisation strategy for hybrid electric vehicles,” *Renewable and Sustainable Energy Reviews*, vol. 151, 2021.
4. MathWorks, P4 hybrid-electric vehicle reference example and component data dictionaries, accessed in MATLAB R2026b.
## AI use and personal contributions

I selected the P4 hybrid topic and narrowed the final project to velocity and SOC control. I located and checked component parameters from the MathWorks reference model, ran and verified the MATLAB simulations, examined the numerical results, and compared the controller responses. I used ChatGPT to help work through nonlinear-control concepts, assist with some MATLAB code development and debugging, check the mathematical explanations, and revise the writing and documentation. The results in this repository are from MATLAB simulations that I executed and reviewed, and I am responsible for understanding and explaining the final work.
