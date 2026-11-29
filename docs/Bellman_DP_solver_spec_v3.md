# Bellman DP Lift-and-Coast Controller v3
## FSAE Electric Endurance — Data-Calibrated Energy Management

**Version:** 3.0  
**Method:** Finite-horizon dynamic programming (Bellman recursion)  
**Application:** Formula SAE Electric endurance, 22 laps  
**Control decisions:** Lift duration + DC power cap at braking-zone decision points  
**Primary objective:** Minimize predicted race completion time while maintaining energy reserve and battery voltage constraints.

---

## 1. Overview

The v3 solver is a data-calibrated energy-management optimizer for an electric Formula SAE endurance race.

The solver determines how much the driver should lift off the throttle before braking zones and whether the vehicle should operate under a lower DC power ceiling. It optimizes these decisions across the entire planned race, rather than applying a fixed lift duration at every braking zone.

The optimization is formulated as a finite-horizon dynamic programming problem.

At each decision point, the solver considers:

- The remaining usable battery energy.
- The location of the vehicle within the race.
- The available lift durations.
- The available DC power caps.
- The estimated time penalty of each action.
- The estimated energy consumption of each action.
- The battery voltage feasibility of the action.

The solver is built using logged track and vehicle data. It estimates the effect of lifting and power limiting, discretizes remaining energy, and recursively computes a minimum-time policy.

### 1.1 Optimization objective

The objective is to minimize total predicted race time:

\[
\boxed{
\min_{\pi}\sum_{k=0}^{K-1}
\Delta t_k(a_k)
+
t_{\mathrm{tail}}
}
\]

subject to:

\[
E_k \geq 0
\]

and the voltage feasibility constraints enforced by the solver.

Here, \(\pi\) denotes the policy that maps the current decision index and remaining energy to a selected action.

The energy reserve is incorporated into the definition of the usable energy budget. Consequently, the solver does not need to separately penalize crossing the reserve in its primary objective.

---

## 2. Race representation and decision structure

### 2.1 Race horizon

The race is represented as a sequence of braking-zone decisions repeated over 22 laps.

Let:

- \(N=22\): number of laps.
- \(Z\): number of braking zones per lap after zone merging and filtering.
- \(K=NZ\): total number of decision stages.

The global decision index is:

\[
\boxed{
k=nZ+z
}
\]

where:

- \(n\in\{0,\ldots,N-1\}\) is the zero-indexed lap.
- \(z\in\{0,\ldots,Z-1\}\) is the zero-indexed braking zone.

The zone index at a given decision stage is:

\[
\boxed{
z(k)=k\bmod Z
}
\]

Each decision stage corresponds to a particular braking zone on a particular lap.

The race is therefore represented as a finite sequence of discrete decisions:

\[
0,1,2,\ldots,K-1
\]

The solver evaluates decisions backward from the final decision stage to the beginning of the race.

### 2.2 Braking-zone extraction

The solver obtains braking zones from the track file using the `braking_zone` field.

The original binary braking-zone segments are processed as follows:

1. Identify contiguous braking-zone segments.
2. Merge segments separated by gaps of at most 25 m.
3. Remove zones shorter than 3 m.
4. Extract the beginning of each merged zone as the decision location.

The resulting zones are represented as:

\[
\mathcal Z=\{z_1,z_2,\ldots,z_Z\}
\]

Each zone is associated with a braking-zone start position:

\[
b_z
\]

The decision is associated with a braking point, but the lift action is applied before that braking point.

### 2.3 Race-data coordinate

The solver creates a global position coordinate across laps:

\[
\boxed{
x_{\mathrm{global}}=(nL)+x_{\mathrm{lap}}
}
\]

where:

- \(L\): estimated lap length in metres.
- \(x_{\mathrm{lap}}\): position within the current lap.
- \(n\): zero-indexed lap.

The lap length is estimated from the track data:

\[
L=\max(x_{\mathrm{lap}})+1
\]

The global coordinate enables the solver to interpolate vehicle measurements across laps.

---

## 3. State representation

The dynamic programming state is the remaining usable battery energy.

\[
\boxed{
s_k=E_k
}
\]

The decision stage \(k\) implicitly represents the vehicle's position within the race. The state does not separately include speed, temperature, motor torque, or other vehicle conditions.

### 3.1 Energy state

\[
E_k=\text{remaining usable energy above the defined reserve}
\]

Units:

\[
E_k\;[\mathrm{Wh}]
\]

The state represents the remaining energy budget available for the planned race, rather than total battery energy.

The energy state is initialized from the usable-energy estimate:

\[
E_0=E_{\mathrm{budget}}
\]

In the implementation:

\[
E_{\mathrm{budget}}=M["E2"]
\]

This value is estimated from the logged energy-consumption and SoC data.

### 3.2 Energy-state discretization

The continuous energy state is discretized into bins.

The default bin width is:

\[
\boxed{
\Delta E_{\mathrm{bin}}=0.25\;\mathrm{Wh}
}
\]

The discrete energy grid is:

\[
\boxed{
E_i=i\Delta E_{\mathrm{bin}}
}
\]

where:

\[
i\in\{0,1,\ldots,n_b-1\}
\]

The number of bins is:

\[
\boxed{
n_b=
\left\lfloor
\frac{E_{\mathrm{budget}}}
{\Delta E_{\mathrm{bin}}}
\right\rfloor+1
}
\]

In the implementation, the energy axis is constructed using:

\[
E_{\mathrm{axis}}=
\left\{
0,\Delta E_{\mathrm{bin}},
2\Delta E_{\mathrm{bin}},
\ldots
\right\}
\]

The energy state is therefore represented computationally by an integer bin index rather than by a continuous Wh value.

### 3.3 State interpretation

At a given decision stage:

\[
J_k(E)
\]

represents the minimum predicted time required to complete the remaining race from decision stage \(k\), given \(E\) Wh of usable energy remaining.

The state is not a direct measurement of battery energy. It is an estimate derived from the calibrated energy-consumption model and the solver's accounting of energy used.

---

## 4. Action space

The action combines a lift duration and a DC power cap.

\[
\boxed{
a=(c,d)
}
\]

where:

- \(c\): selected DC power cap.
- \(d\): lift duration.

The actions are discretized.

### 4.1 Lift duration

The available lift durations are:

\[
\boxed{
\mathcal D=
\{0,0.25,0.50,0.75,\ldots,2.00\}
}
\]

Thus, the solver considers nine lift-duration values.

The maximum nominal duration is:

\[
d_{\max}=2.0\;\mathrm{s}
\]

A lift duration is applied during the period before the braking point of the current decision zone.

The zero-duration action corresponds to no lift.

### 4.2 Power cap

The available DC power cap levels are:

\[
\boxed{
\mathcal C=
\{
\infty,50,46,42,38,34,30,26
\}\;\mathrm{kW}
}
\]

The power cap is applied to the logged power profile as a clipping operation.

For a logged DC power measurement \(P_i\), the clipped power is:

\[
\boxed{
P_i^{(c)}=\min(P_i,c)
}
\]

where:

- \(P_i\): original logged DC power.
- \(c\): selected DC power ceiling.

The power removed by the cap is:

\[
\boxed{
P_i^{\mathrm{excess}}=
\max(P_i-c,0)
}
\]

The cap is intended to reduce peak battery power demand.

The cap level of \(\infty\) represents an uncapped baseline.

### 4.3 Combined action space

The solver enumerates all lift-duration and cap combinations:

\[
\boxed{
\mathcal A=\mathcal C\times\mathcal D
}
\]

The number of actions is:

\[
|\mathcal A|=|\mathcal C||\mathcal D|
\]

With eight cap levels and nine lift-duration values:

\[
\boxed{
|\mathcal A|=8\times9=72
}
\]

Each action is represented internally by a single integer index:

\[
\boxed{
a=c_i n_J+j
}
\]

where:

- \(c_i\): zero-indexed power-cap index.
- \(j\): zero-indexed lift-duration index.
- \(n_J=|\mathcal D|\): number of lift-duration options.

The corresponding power cap and lift duration can be recovered from the action index.

---

## 5. Data sources and calibration

The solver uses two input files.

### 5.1 Track data

The track file provides the spatial information required to identify braking zones.

The braking-zone locations are extracted from:

- `lap_distance_m`
- `braking_zone`

The track file determines the spatial structure of the decision problem.

### 5.2 Vehicle-data file

The vehicle-data file supplies logged vehicle measurements used to estimate segment performance and energy consumption.

The model uses fields including:

- `lap`
- `time_s`
- `lap_distance_m`
- `speed_kmh`
- `dc_power_kw`
- `cum_energy_kwh`
- `soc_pct`
- `bus_voltage_v`
- `bus_current_a`

The solver converts speed to metres per second:

\[
\boxed{
v_{\mathrm{m/s}}=
\frac{v_{\mathrm{km/h}}}{3.6}
}
\]

It converts cumulative energy from kWh to Wh:

\[
\boxed{
E_{\mathrm{Wh}}=
1000E_{\mathrm{kWh}}
}
\]

### 5.3 Interpolation

The solver constructs global arrays across the available laps and sorts them by global track position.

Measurements are interpolated using linear interpolation:

\[
\hat y(x)=\operatorname{interp}(x,\{x_i,y_i\})
\]

This allows the solver to estimate time, speed, energy, and other quantities at the exact decision locations even when logged samples do not coincide with the braking-zone coordinates.

### 5.4 Calibration laps

The default calibration range is:

\[
\boxed{
\mathcal L_{\mathrm{cal}}=
\{1,2,\ldots,14\}
}
\]

The model averages segment quantities over the calibration laps that are available and valid for each zone.

The calibration is therefore based on empirical vehicle performance, not on a complete first-principles simulation of the vehicle.

---

## 6. Baseline segment model

For each braking zone, the solver estimates a baseline segment time and energy consumption.

### 6.1 Baseline segment time

Let \(t_a\) and \(t_b\) be the interpolated times at the start and end of a segment.

\[
\boxed{
\Delta t_{\mathrm{base}}=t_b-t_a
}
\]

For a given zone \(z\), the solver averages the segment times over the calibration laps:

\[
\boxed{
\bar t_z=
\frac{1}{N_z}
\sum_{n\in\mathcal L_z}
\Delta t_{n,z}
}
\]

where:

- \(\mathcal L_z\): calibration laps with usable observations for zone \(z\).
- \(N_z=|\mathcal L_z|\).

### 6.2 Baseline energy

Using the cumulative logged energy measurement:

\[
\boxed{
\Delta E_{\mathrm{base}}=
E_{\mathrm{cum}}(x_b)
-
E_{\mathrm{cum}}(x_a)
}
\]

The baseline segment energy is averaged across the calibration laps:

\[
\boxed{
\bar E_z=
\frac{1}{N_z}
\sum_{n\in\mathcal L_z}
\Delta E_{n,z}
}
\]

Units:

\[
\bar E_z\;[\mathrm{Wh}]
\]

The baseline segment energy is used as the starting point for estimating the energy effect of the action.

### 6.3 Baseline peak power

For a segment, the peak logged power is:

\[
\boxed{
P_{\mathrm{peak},z}=
\max_{i\in z}P_i
}
\]

The solver uses the maximum observed peak across its calibration segment observations when constructing the zone-level peak-power estimate.

This estimate is used in the voltage constraint.

---

## 7. Lift-and-coast physics model

The solver estimates the effect of lifting before the braking point using a simplified coast-down model.

### 7.1 Coast-down acceleration

During a lift action, the vehicle is modeled as decelerating under aerodynamic drag and rolling resistance.

The longitudinal deceleration magnitude is:

\[
\boxed{
a(v)=
\frac{
\frac12\rho C_dA v^2+
C_{rr}mg
}{m}
}
\]

where:

| Variable | Definition | Unit |
|---|---|---|
| \(a(v)\) | Deceleration magnitude during coast | m/s² |
| \(\rho\) | Air density | kg/m³ |
| \(C_dA\) | Drag coefficient multiplied by frontal area | m² |
| \(C_{rr}\) | Rolling-resistance coefficient | Dimensionless |
| \(m\) | Vehicle mass | kg |
| \(g\) | Gravitational acceleration | m/s² |
| \(v\) | Vehicle speed | m/s |

Default parameters:

\[
\begin{aligned}
m&=300\;\mathrm{kg}\\
\rho&=1.2\;\mathrm{kg/m^3}\\
C_dA&=1.1\;\mathrm{m^2}\\
C_{rr}&=0.018\\
g&=9.81\;\mathrm{m/s^2}
\end{aligned}
\]

### 7.2 Numerical integration

The coast-down model integrates the speed and distance over a selected lift duration.

The duration \(d\) is divided into \(n=60\) integration steps.

\[
\boxed{
h=\frac{d}{n}
}
\]

At each step:

\[
\boxed{
v_{i+1}=
\max(v_i-a(v_i)h,1)
}
\]

Distance is accumulated as:

\[
\boxed{
s_{i+1}=s_i+v_i h
}
\]

The resulting outputs are:

\[
\boxed{
v_{\mathrm{end}}=v_n
}
\]

and:

\[
\boxed{
s_{\mathrm{coast}}=s_n
}
\]

where \(v_{\mathrm{end}}\) is the predicted speed after the lift and \(s_{\mathrm{coast}}\) is the estimated distance covered during the coast.

The model uses a lower speed bound of 1 m/s during integration.

### 7.3 Lift-action location

The lift is applied during the period preceding the braking point.

The solver estimates the initial speed for the coast from the logged data, interpolating speed at the point corresponding to the selected lift duration before the braking point.

The lift action is therefore associated with a particular braking-zone approach rather than with an arbitrary interval within the race.

### 7.4 Lift distance

The solver estimates the distance covered during the lift:

\[
s_{\mathrm{coast}}(d)
\]

The logged braking-zone approach distance corresponding to the selected lift is represented as:

\[
s_{\mathrm{available}}(d)
\]

The residual distance is:

\[
\boxed{
s_{\mathrm{deficit}}=
\max(
s_{\mathrm{available}}-
s_{\mathrm{coast}},0
)
}
\]

This residual distance is used to estimate the time penalty associated with the lift.

### 7.5 Lift time penalty

The additional time attributable to the lift is approximated as:

\[
\boxed{
\Delta t_{\mathrm{lift}}=
k_{\mathrm{time}}
\frac{s_{\mathrm{deficit}}}
{\frac12(v_{\mathrm{start}}+v_{\mathrm{end}})}
}
\]

where:

- \(k_{\mathrm{time}}\): lift-time scaling parameter.
- \(v_{\mathrm{start}}\): speed at the beginning of the modeled lift.
- \(v_{\mathrm{end}}\): speed at the end of the modeled lift.

Default:

\[
k_{\mathrm{time}}=1.0
\]

This is a simplified time-penalty approximation. It does not explicitly simulate the subsequent driver acceleration trajectory or a full vehicle longitudinal dynamics model.

---

## 8. Power-cap model

Power limiting is modeled by clipping logged DC power above the selected ceiling.

### 8.1 Excess power

\[
\boxed{
P_{\mathrm{excess}}=
\max(P-c,0)
}
\]

The excess-power profile is used to estimate the performance penalty of operating below the logged baseline power.

### 8.2 Estimated speed loss

The code estimates the speed loss associated with excess power using a simplified incremental relation.

For each sample:

\[
\boxed{
\Delta v_{i+1}=
\max\left(
\Delta v_i-
\frac{
\eta_{\mathrm{drive}}
P_{\mathrm{excess},i}1000
}{
mv_i
}\Delta t,
-\frac12v_i
\right)
}
\]

where:

- \(\eta_{\mathrm{drive}}\): drive-efficiency scaling factor.
- \(P_{\mathrm{excess},i}\): excess DC power in kW.
- \(m\): vehicle mass.
- \(v_i\): logged speed in m/s.
- \(\Delta t\): sample interval.
- \(\Delta v_i\): estimated cumulative speed deviation.

The implementation uses:

\[
\eta_{\mathrm{drive}}=0.9
\]

and:

\[
\Delta t=0.1\;\mathrm{s}
\]

The power-cap time penalty is calculated by accumulating the estimated effect of this speed deviation:

\[
\boxed{
\Delta t_{\mathrm{cap}}=
\sum_i
\Delta t
\left(
\frac{v_i}{v_i+\Delta v_i}-1
\right)
}
\]

This is averaged across calibration observations for the zone.

### 8.3 Power-cap energy reduction

The power removed by the cap is:

\[
\boxed{
\Delta E_{\mathrm{cap}}=
\frac{
\sum_i
P_{\mathrm{excess},i}
\Delta t
}{3.6}
}
\]

when \(P_{\mathrm{excess}}\) is measured in kW, \(\Delta t\) is in seconds, and the result is expressed in Wh.

The cap-energy estimate is averaged across calibration observations.

### 8.4 Cap-adjusted segment time

The modeled segment time under a power cap is:

\[
\boxed{
\Delta t_{\mathrm{segment}}=
\bar t_z+
k_{\mathrm{dtime}}\Delta t_{\mathrm{cap}}
+
\Delta t_{\mathrm{lift}}
}
\]

where:

- \(\bar t_z\): baseline segment time.
- \(k_{\mathrm{dtime}}\): power-cap time-penalty scaling parameter.
- \(\Delta t_{\mathrm{cap}}\): estimated power-cap time penalty.
- \(\Delta t_{\mathrm{lift}}\): estimated lift time penalty.

Default:

\[
k_{\mathrm{dtime}}=1.0
\]

---

## 9. Energy model for combined actions

The action energy estimate combines baseline energy, power-cap savings, lift savings, and a regenerative-braking adjustment.

### 9.1 Lift energy savings

For a lift action of duration \(d\), the solver estimates the energy that would otherwise have been consumed during the lift window.

The logged DC power in that window is clipped at the selected power cap:

\[
\boxed{
P_i^{(c)}=\min(P_i,c)
}
\]

The lift energy estimate is:

\[
\boxed{
\Delta E_{\mathrm{lift}}=
k_{\mathrm{energy}}
\frac{
\sum_i P_i^{(c)}\Delta t
}{3.6}
}
\]

The solver averages this quantity across calibration laps.

Default:

\[
k_{\mathrm{energy}}=1.0
\]

This estimate represents avoided energy draw during the modeled lift interval.

### 9.2 Cap energy savings

The cap energy savings are:

\[
\boxed{
\Delta E_{\mathrm{cap}}=
\frac{
\sum_i
\max(P_i-c,0)\Delta t
}{3.6}
}
\]

This is the energy associated with the power removed by the cap.

### 9.3 Regenerative-braking adjustment

The solver estimates the potential regenerative energy forgone when the vehicle reaches the braking zone at a lower speed.

It calculates a zone-specific regenerative-energy coefficient:

\[
\boxed{
k_{\mathrm{reg},z}
}
\]

from the logged negative-power observations.

The coefficient is estimated using:

\[
\boxed{
k_{\mathrm{reg},z}=
\frac{
-\sum_i\min(P_i,0)\Delta t/3.6
}{
\max(v_0^2-v_1^2,1)
}
}
\]

where:

- \(P_i\): logged DC power, including negative power.
- \(v_0\): speed at the beginning of the braking-zone interval.
- \(v_1\): speed at the end of the interval.
- \(\Delta t\): sample interval.

The solver estimates a final speed after applying the lift and cap adjustments:

\[
\boxed{
v_{\mathrm{fin}}=
\max(v_{\mathrm{end}}+\Delta v_{\mathrm{cap}},1)
}
\]

The regenerative-energy adjustment is:

\[
\boxed{
\Delta E_{\mathrm{regen}}=
k_{\mathrm{reg},z}
\max(v_{\mathrm{brake}}^2-v_{\mathrm{fin}}^2,0)
}
\]

This adjustment is applied when the action includes a lift or the power-cap model predicts a speed loss.

The adjustment increases modeled energy consumption to account for potentially reduced regenerative braking.

### 9.4 Net action energy

The modeled net energy consumption of the combined action is:

\[
\boxed{
\Delta E_{\mathrm{action}}=
\max\left(
\bar E_z-
\Delta E_{\mathrm{cap}}-
\Delta E_{\mathrm{lift}}+
\Delta E_{\mathrm{regen}},
0
\right)
}
\]

The action energy is therefore constrained to be nonnegative.

This quantity is stored in the action table for each zone and action combination.

---

## 10. Action feasibility restrictions

Not every lift duration is valid at every braking-zone approach.

### 10.1 Maximum lift duration relative to segment time

The code requires:

\[
\boxed{
d\leq0.8t_{\mathrm{free},z}
}
\]

where \(t_{\mathrm{free},z}\) is an estimated available time interval associated with the approach to the braking zone.

The maximum lift fraction is:

\[
f_{\mathrm{lift,max}}=0.8
\]

### 10.2 Maximum lift distance

The code also imposes:

\[
\boxed{
s_{\mathrm{available}}\leq85\;\mathrm{m}
}
\]

This is implemented using the estimated distance associated with the lift action.

The purpose of this constraint is to limit lift actions to the intended approach window.

### 10.3 Infeasible action penalty

Actions violating the duration or distance restrictions are assigned:

\[
\boxed{
\Delta t=10^6
}
\]

\[
\boxed{
\Delta E=10^6
}
\]

The large penalty effectively removes the action from consideration during normal optimization.

---

## 11. Battery-energy reserve

### 11.1 Reserve definition

The solver operates using a usable energy budget defined relative to a reserve SoC.

The code parameter is:

\[
\boxed{
\texttt{soc\_reserve}=4.6
}
\]

This is the reserve used when estimating the energy budget in the supplied v3 code.

The separate race feasibility gate is:

\[
\boxed{
\texttt{soc\_gate}=2.0\%
}
\]

The implementation therefore has two reserve-related settings that must not be confused:

| Parameter | Value | Role |
|---|---:|---|
| `soc_reserve` | 4.6% | SoC used to estimate the energy budget |
| `soc_gate` | 2.0% | End-of-race feasibility check |

<ins>Important implementation note:</ins> The supplied code uses 4.6% in its energy-budget calibration, although several comments and printed descriptions refer to a 2% reserve. This discrepancy must be resolved before treating the energy budget as a verified 2% reserve budget.

### 11.2 Energy-to-SoC mapping

The solver constructs a monotonic energy-consumption and SoC relationship.

It uses:

\[
E_{\mathrm{cum}}
\]

and:

\[
\mathrm{SoC}
\]

from the logged dataset.

The cumulative energy is monotonically increasing:

\[
\boxed{
E_{\mathrm{cum}}^{*}=
\operatorname{cummax}(E_{\mathrm{cum}})
}
\]

The SoC is monotonically decreasing:

\[
\boxed{
\mathrm{SoC}^{*}=
\operatorname{cummin}(\mathrm{SoC})
}
\]

The data is then used to interpolate an energy-consumption value corresponding to the configured reserve SoC.

### 11.3 Usable-energy budget

The energy-budget estimate is:

\[
\boxed{
E_{\mathrm{budget}}=
\operatorname{interp}
\left(
\mathrm{SoC}_{\mathrm{reserve}},
\mathrm{SoC}^{*},
E_{\mathrm{cum}}^{*}
\right)
}
\]

The code stores this quantity as `E2`.

The energy state is subsequently measured relative to this budget.

### 11.4 SoC corresponding to the energy state

The remaining energy state is converted into an implied SoC using:

\[
\boxed{
\mathrm{SoC}(E)=
\operatorname{interp}
\left(
E_{\mathrm{budget}}-E,
E_{\mathrm{cum}}^{*},
\mathrm{SoC}^{*}
\right)
}
\]

This mapping is used to evaluate battery voltage at a given remaining energy state.

---

## 12. Battery voltage model

The solver imposes a voltage constraint to avoid operating at a predicted voltage below its cutoff threshold.

### 12.1 Equivalent circuit

The battery pack is modeled using an open-circuit voltage and a lumped internal resistance.

\[
\boxed{
V=OCV(\mathrm{SoC})-RI
}
\]

where:

| Variable | Definition | Unit |
|---|---|---|
| \(V\) | Predicted terminal voltage | V |
| \(OCV\) | Estimated open-circuit voltage | V |
| \(R\) | Estimated pack internal resistance | Ω |
| \(I\) | Battery current | A |
| SoC | State of charge | % |

### 12.2 Power relationship

For a specified power demand:

\[
\boxed{
P=VI
}
\]

Therefore:

\[
I=\frac{P}{V}
\]

Substituting into the voltage equation:

\[
V=OCV-\frac{RP}{V}
\]

Multiplying by \(V\):

\[
V^2-OCV\cdot V+RP=0
\]

This is a quadratic equation in terminal voltage.

### 12.3 Voltage solution

The solutions are:

\[
V=
\frac{
OCV\pm\sqrt{OCV^2-4RP}
}{2}
\]

The solver selects the higher-voltage solution:

\[
\boxed{
V_{\mathrm{pred}}=
\frac{
OCV+\sqrt{OCV^2-4RP}
}{2}
}
\]

The discriminant is:

\[
\boxed{
D=OCV^2-4RP
}
\]

If:

\[
D<0
\]

the model treats the voltage solution as infeasible and returns zero voltage.

### 12.4 Power units

The solver converts power from kW to W when evaluating the quadratic:

\[
\boxed{
P_{\mathrm{W}}=1000P_{\mathrm{kW}}
}
\]

Therefore:

\[
\boxed{
V_{\mathrm{pred}}=
\frac{
OCV+\sqrt{
OCV^2-4R(1000P_{\mathrm{kW}})
}
}{2}
}
\]

### 12.5 OCV model

The solver fits a polynomial relationship between SoC and voltage using valid logged observations.

The model uses a third-order polynomial basis in SoC:

\[
\boxed{
OCV(\mathrm{SoC})=
\beta_2\mathrm{SoC}^2+
\beta_1\mathrm{SoC}+
\beta_0
}
\]

The coefficients are estimated through least squares using the selected training samples.

The fitted polynomial is used to estimate OCV for the voltage feasibility calculation.

For SoC above 35%, the solver clamps the input to 35%:

\[
\boxed{
OCV(\mathrm{SoC})=
OCV\left(
\min(\mathrm{SoC},35)
\right)
}
\]

The implementation therefore does not extrapolate its fitted polynomial beyond 35% SoC.

### 12.6 Internal-resistance estimation

The fitted regression includes a current term:

\[
\boxed{
V_{\mathrm{bus}}=
\beta_2\mathrm{SoC}^2+
\beta_1\mathrm{SoC}+
\beta_0+
\beta_I I
}
\]

The internal resistance is extracted as:

\[
\boxed{
R=-\beta_I
}
\]

This is a fitted lumped resistance estimate, rather than a direct electrochemical measurement.

### 12.7 Voltage fitting data

The supplied implementation uses samples satisfying:

\[
V_{\mathrm{bus}}>V_{\mathrm{cut}}+0.5
\]

and:

\[
\mathrm{SoC}<35
\]

The fitting threshold is:

\[
V_{\mathrm{cut}}=392\;\mathrm{V}
\]

The fitted model is used to predict voltage under different energy states and power-cap actions.

---

## 13. Voltage constraints during optimization

### 13.1 Voltage cutoff

The nominal voltage cutoff is:

\[
\boxed{
V_{\mathrm{cut}}=392\;\mathrm{V}
}
\]

### 13.2 Planning safety margin

The solver adds a planning margin:

\[
\boxed{
V_{\mathrm{margin}}=8\;\mathrm{V}
}
\]

The default planning threshold is therefore:

\[
\boxed{
V_{\mathrm{plan}}=
392+8=400\;\mathrm{V}
}
\]

The solver masks actions that violate this planning threshold.

The 400 V threshold is a planning constraint, not the actual race cutoff.

### 13.3 High-voltage guard

The code also defines:

\[
\boxed{
V_{\mathrm{guard,hi}}=405\;\mathrm{V}
}
\]

and:

\[
\boxed{
V_{\mathrm{guard,lo}}=400\;\mathrm{V}
}
\]

These values appear in the parameter dictionary.

However, the supplied solver does not actively use these guard parameters in the voltage-mask calculations.

The actual planning voltage mask uses the cutoff plus the configurable margin.

Consequently, the implemented nominal mask is 400 V, not a hysteretic 400–405 V control band.

### 13.4 Power limit in voltage calculations

The voltage calculation uses the minimum of the selected cap and the maximum allowed DC power:

\[
\boxed{
P_{\mathrm{voltage}}=
\min(c,75\;\mathrm{kW})
}
\]

The default maximum power is:

\[
P_{\max}=75\;\mathrm{kW}
\]

The voltage feasibility calculation therefore does not evaluate arbitrarily high power demands.

### 13.5 Voltage feasibility mask

For an energy state \(E\), a power cap \(c\), and a predicted SoC:

\[
\boxed{
\mathcal V(E,c)=
\begin{cases}
1,&V_{\mathrm{pred}}(E,c)\geq400\;\mathrm{V}\\
0,&V_{\mathrm{pred}}(E,c)<400\;\mathrm{V}
\end{cases}
}
\]

This is the default voltage-feasibility test.

The voltage mask is evaluated at the beginning and the predicted end of the segment.

### 13.6 Start- and end-state voltage checks

The solver requires voltage feasibility at both:

\[
E_{\mathrm{start}}
\]

and:

\[
E_{\mathrm{end}}=
E_{\mathrm{start}}-
\Delta E_{\mathrm{action}}
\]

The voltage mask is evaluated using the energy state at the beginning of the decision stage and the discretized predicted remaining energy after the action.

This is intended to prevent a selected action from entering or ending a segment in a state that violates the planning voltage threshold.

---

## 14. Bellman dynamic programming formulation

### 14.1 Value function

The value function is:

\[
\boxed{
J_k(E)=
\text{minimum remaining predicted race time}
}
\]

given:

- Decision stage \(k\).
- Remaining usable energy \(E\).

### 14.2 Terminal condition

At the final decision stage, the solver must complete the remaining race segment after the final braking-zone decision.

This segment is represented by the terminal tail.

The terminal energy requirement is:

\[
\boxed{
E\geq\Delta E_{\mathrm{tail}}
}
\]

The terminal voltage requirement is also evaluated.

The terminal value function is:

\[
\boxed{
J_{\mathrm{tail}}(E)=
\begin{cases}
t_{\mathrm{tail}},&
\text{if terminal energy and voltage constraints are satisfied}\\
\infty,&
\text{otherwise}
\end{cases}
}
\]

The tail is the remaining race segment after the final decision point on lap 22.

### 14.3 Bellman recursion

The recursive optimization is:

\[
\boxed{
J_k(E)=
\min_{a\in\mathcal A}
\left[
\Delta t_k(a)+
J_{k+1}
\left(
E-\Delta E_k(a)
\right)
\right]
}
\]

subject to:

\[
E-\Delta E_k(a)\geq0
\]

and the voltage feasibility constraints.

More explicitly:

\[
\boxed{
\begin{aligned}
J_k(E)=\min_{a\in\mathcal A}\quad&
\Delta t_k(a)+J_{k+1}(E')\\
\text{subject to}\quad&
E'=E-\Delta E_k(a)\\
&E'\geq0\\
&V_k(E,a)\geq V_{\mathrm{plan}}\\
&V_{k+1}(E',a)\geq V_{\mathrm{plan}}\\
&a\text{ satisfies action restrictions}
\end{aligned}
}
\]

The voltage constraints are enforced using the solver's discrete masks.

### 14.4 Backward recursion

The solver begins at the final decision stage and moves backward:

\[
\boxed{
k=K-1,K-2,\ldots,0
}
\]

For each stage, it evaluates the available actions at each energy bin.

The action with the lowest feasible total cost is selected.

### 14.5 Policy extraction

The optimal action is stored as:

\[
\boxed{
\pi_k(E)=
\arg\min_{a\in\mathcal A}
\left[
\Delta t_k(a)+J_{k+1}(E')
\right]
}
\]

The solver stores the action index in the policy array.

The policy is therefore a two-dimensional lookup table:

\[
\boxed{
\pi[k,i]
}
\]

where:

- \(k\): global race decision stage.
- \(i\): remaining-energy bin.

### 14.6 Forward execution

During forward simulation, the current remaining energy is converted into an energy-bin index:

\[
\boxed{
i=
\left\lfloor
\frac{E}{\Delta E_{\mathrm{bin}}}
\right\rfloor
}
\]

The action is selected from the stored policy:

\[
\boxed{
a_k=\pi[k,i]
}
\]

The action is then applied to the forward rollout model.

The remaining energy is updated:

\[
\boxed{
E_{k+1}=E_k-\Delta E_k(a_k)
}
\]

and time is updated:

\[
\boxed{
t_{k+1}=t_k+\Delta t_k(a_k)
}
\]

This process continues until all decision stages have been executed.

---

## 15. Conservative energy discretization

### 15.1 Energy inflation

The solver inflates modeled energy consumption before discretization.

The default inflation factor is:

\[
\boxed{
\epsilon_E=0.03
}
\]

This represents a 3% energy-consumption inflation in the planning model.

The inflated energy consumption is:

\[
\boxed{
\Delta E_{\mathrm{inflated}}=
\Delta E_{\mathrm{action}}(1+\epsilon_E)
}
\]

### 15.2 Conservative binning

The inflated energy consumption is converted into bins using ceiling rounding:

\[
\boxed{
b_E=
\left\lceil
\frac{
\Delta E_{\mathrm{action}}(1+\epsilon_E)
}{
\Delta E_{\mathrm{bin}}
}
\right\rceil
}
\]

The code includes a small numerical adjustment:

\[
\boxed{
b_E=
\left\lceil
\frac{
\Delta E_{\mathrm{action}}(1+\epsilon_E)
}{
\Delta E_{\mathrm{bin}}
}
-10^{-9}
\right\rceil
}
\]

This prevents small floating-point errors near exact bin boundaries from unnecessarily rounding a value upward.

### 15.3 Why ceiling rounding is used

The energy consumption is rounded upward rather than downward.

This means the DP assumes an action consumes at least its modeled energy cost after inflation and binning.

The resulting transition is:

\[
\boxed{
i_{\mathrm{next}}=i-b_E
}
\]

The action becomes infeasible when:

\[
\boxed{
i-b_E<0
}
\]

This conservative discretization helps prevent the optimizer from exploiting fractional energy-bin artifacts.

---

## 16. Fallback policy

The solver includes a fallback action when no feasible action is found for a state.

The fallback is selected from the valid action set according to:

\[
\boxed{
a_{\mathrm{safe}}=
\arg\min_{a}
\left(
\Delta E_k(a),
P_{\mathrm{peak},k}(a)
\right)
}
\]

The selection prioritizes:

1. Lowest modeled energy consumption.
2. Lowest modeled peak power.

The fallback action is used when the Bellman optimization finds no finite feasible value for a state.

This mechanism prevents the policy array from remaining without an action.

<ins>Important:</ins> The fallback does not guarantee that the state is actually feasible. It is an emergency policy-selection mechanism, not a proof that the vehicle can finish the race from an energy or voltage-infeasible state.

---

## 17. Forward simulation and policy evaluation

The solver evaluates the selected policy using a forward rollout.

### 17.1 Initial energy

The default rollout begins with:

\[
\boxed{
E_0=E_{\mathrm{budget}}
}
\]

An optional aggressive-start stress test reduces initial energy:

\[
\boxed{
E_0=
E_{\mathrm{budget}}(1-f_{\mathrm{pre}})
}
\]

where:

- \(f_{\mathrm{pre}}\): fraction of usable energy consumed before the rollout begins.

For example:

\[
f_{\mathrm{pre}}=0.03
\]

represents a 3% reduction in initial usable energy.

### 17.2 Time accumulation

For each decision:

\[
\boxed{
t\leftarrow t+\Delta t_k(a_k)
}
\]

### 17.3 Energy accumulation

For each decision:

\[
\boxed{
E\leftarrow E-\Delta E_k(a_k)
}
\]

### 17.4 Voltage evaluation

The solver estimates voltage at the end of each decision segment using:

- The implied SoC.
- The selected power cap.
- The fitted OCV model.
- The fitted internal resistance.

The minimum predicted voltage is recorded.

### 17.5 Tail execution

After all decision stages:

\[
\boxed{
E_{\mathrm{final}}=
E-\Delta E_{\mathrm{tail}}
}
\]

\[
\boxed{
t_{\mathrm{final}}=
t+t_{\mathrm{tail}}
}
\]

The tail is included in the race completion time and energy accounting.

### 17.6 Feasibility

The rollout is considered feasible when:

\[
\boxed{
\mathrm{SoC}_{\mathrm{end}}\geq2.0\%
}
\]

and:

\[
\boxed{
V_{\min}\geq392\;\mathrm{V}
}
\]

The rollout uses the actual 392 V cutoff for its feasibility flag, while the planning DP ordinarily uses the higher 400 V planning threshold.

This distinction allows the rollout to report whether the simulated race remains above the nominal cutoff.

---

## 18. Benchmark strategies

The solver compares the dynamic programming policy with several alternative strategies.

### 18.1 Flat-out baseline

The flat-out baseline uses:

\[
\boxed{
d=0,\qquad c=\infty
}
\]

It applies no lift and no power cap.

This provides a reference for the unmanaged energy consumption and predicted race time.

### 18.2 Uniform static lift

The static-lift benchmark selects a single lift duration:

\[
\boxed{
d^*
}
\]

and repeats it across all braking zones.

The candidate lift duration is evaluated through forward simulation.

The best feasible static duration is selected according to race time.

This is a fixed-action benchmark, not a dynamic policy.

### 18.3 Lift-only Bellman DP

The lift-only DP restricts the action set to:

\[
\boxed{
c=\infty
}
\]

The optimizer still adapts lift duration based on decision stage and remaining energy.

This isolates the effect of dynamic lift control without power-cap decisions.

### 18.4 Lift-and-cap Bellman DP

The full DP uses:

\[
\boxed{
a=(c,d)
}
\]

and optimizes lift duration and DC power cap jointly.

This is the principal v3 strategy.

### 18.5 Energy-only DP

The energy-only DP removes the voltage feasibility masks and disables energy inflation.

It retains the energy-state optimization and action-cost model.

This is intended to provide a comparison against the voltage-constrained, conservative DP.

It is not a rigorous mathematical lower bound unless the underlying transition and cost models are otherwise consistent and the relaxed problem is properly defined.

### 18.6 Best repeating pattern

The repeating-pattern benchmark finds a per-zone action pattern:

\[
\boxed{
\mathbf a=
(a_1,a_2,\ldots,a_Z)
}
\]

and repeats it identically on every lap.

The pattern is selected through a one-lap energy-budget optimization and then evaluated through the full forward rollout.

This provides a benchmark for a static per-zone pattern without the energy-state adaptation of the full race DP.

The lift-only version restricts the repeating pattern to uncapped actions.

---

## 19. Robustness and stress tests

The supplied v3 implementation evaluates several stress scenarios.

### 19.1 Aggressive-start energy stress

The rollout begins with less energy than the nominal initial condition.

\[
\boxed{
E_0=E_{\mathrm{budget}}(1-f_{\mathrm{pre}})
}
\]

The default stress scenario is:

\[
f_{\mathrm{pre}}=0.03
\]

This tests how the policy performs when the race begins with an energy deficit relative to the planning assumption.

### 19.2 Energy-consumption noise

The forward rollout optionally perturbs action energy:

\[
\boxed{
\Delta E_{\mathrm{actual}}=
\Delta E_{\mathrm{model}}
(1+\eta)
}
\]

where:

\[
\boxed{
\eta\sim\mathcal N(0,\sigma^2)
}
\]

The default noise level for the stress test is:

\[
\sigma=0.05
\]

The model therefore applies a normally distributed 5% energy perturbation to each action's predicted energy consumption.

The noise is generated using a seeded random-number generator for reproducibility.

### 19.3 Resistance stress

The solver evaluates a scenario where the actual resistance is increased relative to the nominal fitted resistance.

\[
\boxed{
R_{\mathrm{actual}}=
r_{\mathrm{true}}R_{\mathrm{model}}
}
\]

The default stress factor is:

\[
r_{\mathrm{true}}=1.5
\]

The nominal policy is evaluated under this increased resistance.

A second policy is solved using the increased resistance assumption and evaluated under the same stressed resistance.

This comparison tests the effect of planning under a more conservative resistance model.

### 19.4 Monte Carlo evaluation

The solver runs 50 simulations using different random seeds.

Each rollout uses the 5% energy-noise model.

The reported metrics include:

- Mean race time.
- Standard deviation of race time.
- Feasibility percentage.

The feasibility percentage is:

\[
\boxed{
F=
\frac{
N_{\mathrm{feasible}}
}{
N_{\mathrm{runs}}
}\times100\%
}
\]

For 50 simulations:

\[
N_{\mathrm{runs}}=50
\]

This Monte Carlo evaluation provides a limited estimate of robustness to the implemented energy perturbation.

It does not represent a comprehensive stochastic vehicle model or guarantee performance under all race conditions.

---

## 20. Validation procedures

The solver includes two separate validation procedures.

### 20.1 Segment-model holdout validation

The baseline segment model is fitted using laps 1–7 and evaluated against laps 8–14.

The two model builds are:

\[
\boxed{
A=\operatorname{buildModel}(\mathcal L=1\text{--}7)
}
\]

\[
\boxed{
B=\operatorname{buildModel}(\mathcal L=8\text{--}14)
}
\]

The validation compares predicted baseline segment time and energy.

### 20.2 Aggregate time error

\[
\boxed{
e_t=
\frac{
\sum_z t_z^{A}-\sum_z t_z^{B}
}{
\sum_z t_z^{B}
}\times100\%
}
\]

### 20.3 Aggregate energy error

\[
\boxed{
e_E=
\frac{
\sum_z E_z^{A}-\sum_z E_z^{B}
}{
\sum_z E_z^{B}
}\times100\%
}
\]

### 20.4 Segment time MAPE

\[
\boxed{
\mathrm{MAPE}_t=
\frac{1}{Z}
\sum_{z=1}^{Z}
\left|
\frac{
t_z^{A}-t_z^{B}
}{
t_z^{B}
}
\right|
\times100\%
}
\]

### 20.5 Segment energy error

The segment energy error uses a denominator floor of 5 Wh:

\[
\boxed{
\mathrm{MAPE}_E=
\frac{1}{Z}
\sum_{z=1}^{Z}
\left|
\frac{
E_z^{A}-E_z^{B}
}{
\max(|E_z^{B}|,5)
}
\right|
\times100\%
}
\]

The denominator floor prevents small energy values from generating disproportionately large percentage errors.

These metrics assess consistency between the two sets of logged laps.

They do not directly validate the simulated effect of lift duration or power caps.

### 20.6 Voltage holdout validation

The voltage model is fitted using samples from laps 11–13 and tested using laps 14–15.

The samples are restricted to:

\[
V_{\mathrm{bus}}>392.5\;\mathrm{V}
\]

and:

\[
\mathrm{SoC}<35\%
\]

The model is evaluated using the voltage prediction residual:

\[
\boxed{
r_i=\hat V_i-V_i
}
\]

### 20.7 Voltage RMSE

\[
\boxed{
\mathrm{RMSE}=
\sqrt{
\frac1n
\sum_{i=1}^{n}r_i^2
}
}
\]

### 20.8 Voltage bias

\[
\boxed{
\mathrm{Bias}=
\frac1n
\sum_{i=1}^{n}r_i
}
\]

### 20.9 Worst overprediction

\[
\boxed{
r_{\max}=\max_i r_i
}
\]

Positive residuals represent voltage overprediction.

Voltage overprediction is particularly relevant because it can cause the planning model to incorrectly classify a state as voltage-feasible.

### 20.10 High-current bias

The code also computes the mean residual for test samples satisfying:

\[
I>100\;\mathrm{A}
\]

This provides an additional diagnostic of voltage prediction error under relatively high-current conditions.

---

## 21. Voltage-margin sensitivity analysis

The solver evaluates several planning voltage margins:

\[
\boxed{
m_V\in\{0,5,10,15\}\;\mathrm{V}
}
\]

The planning voltage threshold becomes:

\[
\boxed{
V_{\mathrm{plan}}=392+m_V
}
\]

For each margin, the solver recomputes the DP and evaluates the resulting policy under nominal rollout conditions.

The analysis examines the trade-off between:

- Predicted race time.
- Energy consumption.
- Minimum terminal voltage.
- Policy feasibility.

Increasing the planning margin makes the voltage feasibility constraint more restrictive.

The supplied code restores the global voltage-margin parameter to 10 V after the sensitivity analysis.
