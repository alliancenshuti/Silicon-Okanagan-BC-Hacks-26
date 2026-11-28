# Bellman Dynamic Programming Lift-and-Coast Controller
## FSAE Electric Endurance — Model Specification (v2)

## 1. Project Overview

The controller is designed to optimize energy management during a 22-lap Formula SAE Electric endurance event.

Its objective is to minimize total race time while satisfying battery energy and voltage constraints. It does this by determining when and for how long the driver should lift off the throttle before designated braking zones.

Unlike a fixed lift-and-coast schedule, the controller uses a finite-horizon dynamic programming model to select actions according to the remaining usable battery energy and the current position in the race.

The optimization is based on real vehicle telemetry, track information, and an empirical battery model.

The central idea is:

> Preserve enough battery energy and voltage capability to complete the race while minimizing the time sacrificed to energy conservation.

---

## 2. Problem Formulation

The endurance event is represented as a sequence of discrete decisions.

The 22-lap race is divided into braking zones, which provide opportunities for lift-and-coast interventions.

Each decision corresponds to a particular braking zone on a particular lap.

The optimizer evaluates the consequences of possible lift durations at each decision point and selects the sequence of actions that minimizes accumulated time cost without violating the battery constraints.

This is a finite-horizon deterministic dynamic programming problem.

### 2.1 Decision horizon

Let:

- \(N=22\): number of laps.
- \(Z\): number of identified braking zones per lap.
- \(K=N Z\): total number of decision points, assuming a consistent number of zones per lap.

The decision index is:

\[
k\in\{0,1,\ldots,K-1\}
\]

The index \(k\) identifies the current decision point in the race.

### 2.2 State variables

The current state is:

\[
s_k=(k,E_k)
\]

Where:

| Variable | Description | Unit |
|---|---|---|
| \(k\) | Current decision index | Integer |
| \(E_k\) | Remaining usable energy above the terminal reserve | Wh |

The energy state is defined relative to the minimum 2% terminal SoC reserve.

Therefore:

\[
E_k=E_{\text{available},k}-E_{\text{reserve}}
\]

The optimizer must ensure that sufficient energy remains to finish the race while preserving the required terminal reserve.

A state with negative remaining usable energy is infeasible.

**Interpretation:** The controller does not need to optimize the entire vehicle trajectory directly. It uses the current decision position and remaining energy as its planning state, while the transition model estimates the consequences of each available action.

---

## 3. Decision Variables and Actions

At each decision point, the optimizer selects a lift duration:

\[
d_k\in\mathcal D
\]

Where:

- \(d_k\) is the selected lift duration in seconds.
- \(\mathcal D\) is the discrete set of available lift durations.

For example, an implementation might use:

\[
\mathcal D=\{0,0.25,0.50,\ldots,4.00\}
\]

The exact action set is configurable.

A zero-second lift represents no intervention.

A positive lift duration instructs the driver to release the throttle for the selected period immediately before the corresponding braking point.

The driver-facing interface can translate this decision into a lift cue followed by a release cue.

### Action interpretation

The controller is not simply deciding how much energy to save.

It is deciding where and when energy conservation is most worthwhile relative to its time cost.

Two lift actions with identical durations may have different consequences depending on:

- Vehicle speed.
- Motor power demand.
- Position relative to the braking point.
- Local track characteristics.
- The amount of energy saved during the intervention.

Consequently, the transition model must account for the characteristics of the individual decision zone.

---

## 4. Transition Model

The transition model estimates how an action changes the remaining energy and accumulated race time.

For a decision at stage \(k\), define:

\[
\Delta E_k(d)
\]

as the energy consumed under action \(d\), and:

\[
\Delta t_k(d)
\]

as the corresponding time cost.

The energy transition is:

\[
E_{k+1}=E_k-\Delta E_k(d_k)
\]

The time accumulated across the race is:

\[
T=\sum_{k=0}^{K-1}\Delta t_k(d_k)
\]

The transition estimates are constructed from telemetry and the vehicle's observed operating characteristics.

### 4.1 Energy transition

The energy model estimates the net energy consumed during each decision segment under a particular lift duration.

A lift action reduces propulsion energy consumption by allowing the vehicle to coast rather than maintain throttle.

The amount of energy saved depends on the baseline power profile and the duration and location of the lift.

### 4.2 Time transition

The time model estimates the additional time associated with a lift intervention.

The intervention may reduce vehicle speed before the braking point, changing the time required to traverse the affected segment.

The time cost is therefore action-dependent.

Importantly, the optimization must account for actual incremental time consequences, not simply equate lift duration with time penalty.

### 4.3 Baseline time

If the model uses incremental time penalties rather than complete segment travel times, the baseline segment times are assumed to be constant with respect to the action.

In that case, minimizing the sum of incremental penalties is equivalent to minimizing total race time because the baseline time is constant across candidate policies.

---

## 5. Objective Function: Minimize Total Race Time

The primary optimization objective is:

\[
\boxed{
\min_{\pi}
\sum_{k=0}^{K-1}\Delta t_k(d_k)
}
\]

Where \(\pi\) represents the sequence of decisions across the race.

The optimizer seeks the fastest feasible sequence of lift actions.

It does not attempt to minimize energy consumption independently.

Energy is treated as a constrained resource: the controller should conserve only enough energy to satisfy the battery requirements while avoiding unnecessary time penalties.

### 5.1 Bellman recursion

Define:

\[
J_k(E)
\]

as the minimum remaining time cost from decision point \(k\), given remaining usable energy \(E\).

The Bellman equation is:

\[
\boxed{
J_k(E)=
\min_{d\in\mathcal D}
\left[
\Delta t_k(d)
+
J_{k+1}\left(E-\Delta E_k(d)\right)
\right]
}
\]

The terminal condition is:

\[
J_K(E)=
\begin{cases}
0,&E\geq0\\
+\infty,&E<0
\end{cases}
\]

This terminal condition ensures that the optimizer rejects action sequences that consume more than the available energy above the required reserve.

The Bellman equation evaluates the immediate time cost of an action together with the optimal future cost resulting from the remaining energy.

This is what makes the controller sequential: an action is evaluated not only by its immediate benefit, but also by how it changes the options available later in the race.

### 5.2 Why dynamic programming?

A fixed schedule assigns the same actions regardless of the energy remaining at each decision point.

The Bellman formulation instead considers the remaining energy when selecting each action.

For example:

- If the vehicle has consumed more energy than expected early in the race, the optimizer can select additional or longer lifts later.
- If the vehicle has conserved more energy than expected, it can avoid unnecessary interventions.
- If the remaining energy is sufficient, the optimizer can prioritize lower time-cost actions.

The resulting policy maps the current decision stage and remaining energy to an optimal action.

---

## 6. Battery and Voltage Constraints

Energy availability alone is not sufficient to guarantee battery feasibility.

The battery must also remain above the minimum operating voltage.

The challenge specifies a hard voltage cutoff of:

\[
V_{\min}=392\text{ V}
\]

The controller estimates pack voltage using an empirical battery model:

\[
\boxed{
V_{\text{pack}}=OCV(SoC)-R_{\text{pack}}I
}
\]

Where:

| Variable | Description | Unit |
|---|---|---|
| \(V_{\text{pack}}\) | Estimated pack terminal voltage | V |
| \(OCV(SoC)\) | Open-circuit voltage as a function of SoC | V |
| \(R_{\text{pack}}\) | Estimated pack internal resistance | Ω |
| \(I\) | Battery current | A |
| \(SoC\) | Battery state of charge | % |

The open-circuit voltage relationship is estimated from telemetry, while pack resistance is fitted using voltage and current measurements.

### 6.1 Voltage feasibility

The controller estimates voltage at the segment's peak power demand.

Candidate states that violate the voltage cutoff are masked from the optimization.

The feasibility condition is:

\[
V_{\text{estimated}}\geq392\text{ V}
\]

This introduces a second constraint that cannot be replaced by the terminal SoC reserve.

A battery can have sufficient remaining energy but still experience excessive voltage sag under high current demand.

Conversely, a policy can maintain voltage feasibility while finishing with more energy than the minimum reserve.

### 6.2 Voltage safety margin

A configurable voltage margin may be applied:

\[
V_{\text{estimated}}\geq V_{\min}+M_V
\]

Where \(M_V\) is an additional safety margin in volts.

This margin protects against estimation errors and uncertainty in battery resistance and operating conditions.

The peak-power voltage check is a segment-level approximation. It should not be interpreted as proof that voltage remains above the cutoff at every instant of the vehicle trajectory.

---

## 7. What Is Being Optimized?

The controller balances three interacting quantities:

1. **Race time:** The primary objective to minimize.
2. **Energy consumption:** A constrained resource that must remain within the available battery budget.
3. **Battery voltage:** A feasibility constraint that must be satisfied under power demand.

The model does not assign equal importance to these quantities.

Race time is minimized directly. Energy and voltage define the feasible region within which the optimizer operates.

This distinction is important.

The objective is not:

\[
\min(\text{energy consumption})
\]

Nor is it simply:

\[
\min(\text{lift duration})
\]

Instead, it is:

\[
\boxed{
\text{Minimize race time subject to battery feasibility.}
}
\]

---

## 8. Optimization Trade-offs

### 8.1 Lift duration versus race time

Longer lifts generally reduce propulsion energy consumption.

However, they can also reduce vehicle speed and increase the time required to reach the braking point.

The optimizer must determine whether the energy saved justifies the additional time.

Short lifts may have a favorable time-to-energy trade-off, while longer lifts may provide diminishing returns.

### 8.2 Energy reserve versus performance

Conserving more energy than necessary can unnecessarily increase race time.

Using too much energy early in the race can leave insufficient energy for later laps.

The optimizer therefore allocates energy conservation across the full race rather than applying a uniform strategy.

The terminal reserve prevents the controller from consuming the entire nominal battery capacity.

### 8.3 Voltage versus remaining SoC

The 2% terminal SoC requirement and the 392 V voltage cutoff represent different constraints.

The voltage constraint depends on both battery condition and current demand.

As internal resistance increases, voltage sag becomes more significant.

This means that a strategy that is feasible under nominal battery conditions may become infeasible under degraded conditions, even if its energy consumption is unchanged.

### 8.4 Early aggression versus late conservation

An aggressive early stint can reduce the remaining energy available for later laps.

A fixed schedule cannot necessarily compensate for this change.

The Bellman controller can respond by changing its future lift decisions according to the remaining energy.

This is one of the main reasons for using a sequential optimization framework.

### 8.5 Conservative planning versus unnecessary time loss

A larger voltage margin or energy buffer can improve robustness.

However, excessive conservatism can force the controller to conserve energy unnecessarily.

The design challenge is to preserve enough safety margin to accommodate model error without sacrificing avoidable performance.

### 8.6 Lift-and-coast versus throttle derating

Lift-and-coast and throttle derating are different interventions.

- Lifting removes propulsion demand during a selected interval.
- Throttle derating limits propulsion power during acceleration.

Their time and energy consequences can differ substantially depending on where they are applied.

The current v2 formulation focuses on lift-duration decisions. Any power-derating actions should be treated as a separate action extension rather than assumed to be part of the lift-only model.

---

## 9. Role of Telemetry and Dataset Calibration

The controller uses real telemetry to estimate vehicle and battery behaviour.

Relevant measurements include:

- Vehicle speed.
- Motor RPM.
- Throttle and brake positions.
- Motor torque.
- DC power.
- Bus voltage and current.
- State of charge.
- Cumulative energy.
- Lap and track position.

The telemetry is sampled at 10 Hz.

The datasets provide different operating conditions for model construction and evaluation.

| Dataset | Experimental purpose |
|---|---|
| DS1: Flat-out baseline | Establish unmanaged reference behaviour and demonstrate energy/voltage constraints |
| DS2: Lift-and-coast benchmark | Establish a fixed energy-saving reference |
| DS3: Aggressive early stint | Evaluate adaptation to unexpected early energy consumption |
| DS4: High internal resistance and noise | Evaluate robustness under degraded battery conditions and noisy measurements |
| DS5: Time-optimal benchmark | Compare against a time-oriented reference with a 5% terminal SoC target |

The datasets are not interchangeable.

They provide different evidence about baseline behaviour, battery characteristics, action effects, adaptation and robustness.

In particular, observed baseline telemetry does not automatically establish the counterfactual effect of every possible lift action. Those effects depend on the accuracy of the transition model.

---

## 10. Model Assumptions and Limitations

The current formulation relies on several assumptions.

### 10.1 Markov state sufficiency

The state is represented as:

\[
s_k=(k,E_k)
\]

This assumes that the decision index and remaining energy contain sufficient information to determine future transition costs.

However, vehicle speed, battery temperature and other operating variables may influence future outcomes.

If previous actions materially affect these variables, they may need to be included in an expanded state representation.

### 10.2 Deterministic transitions

The current Bellman formulation uses estimated deterministic transitions.

Noise and uncertainty can be examined through separate simulations, but Monte Carlo evaluation alone does not turn the deterministic model into a stochastic MDP.

A formal stochastic or robust formulation would require explicit treatment of uncertain transitions or parameters.

### 10.3 Transition-model accuracy

The optimizer is only as reliable as its estimates of time, energy and voltage consequences.

A mathematically optimal solution to an inaccurate transition model may not be optimal for the actual vehicle.

Independent validation of action effects is therefore essential.

### 10.4 Voltage approximation

The voltage model estimates voltage at segment peak power rather than continuously simulating battery dynamics.

This is a computationally convenient approximation, not a full electrochemical battery model.

### 10.5 Driver execution

The controller determines recommended lift timing and duration.

Actual driver execution may differ from the recommended action due to reaction time, cue interpretation and throttle-release behaviour.

The physical HMI and driver response are therefore part of the overall control-system validation.

---

## 11. Evaluation Criteria

The controller should be evaluated on more than its nominal race-time estimate.

Important performance measures include:

| Metric | What it evaluates |
|---|---|
| Total race time | Primary optimization objective |
| Terminal SoC | Whether the required energy reserve is preserved |
| Minimum pack voltage | Whether voltage constraints are respected |
| Total lift duration | Overall intervention required |
| Number of lift actions | Frequency of driver interventions |
| Energy prediction error | Accuracy of the energy transition model |
| Voltage prediction error | Accuracy of the battery model |
| Time prediction error | Accuracy of action-related time estimates |
| Disturbance feasibility | Ability to remain feasible under changed conditions |
| Policy adaptability | Ability to respond to different initial energy conditions |

The controller should be compared against flat-out driving, static lift-and-coast strategies and other supplied benchmarks.

Performance claims should distinguish between simulated predictions, telemetry-validated results and independently measured race times.

---

## 12. Summary

The Bellman DP lift-and-coast controller models a 22-lap electric endurance race as a sequence of energy-constrained decisions.

At each braking zone, it selects a lift duration based on the remaining usable energy and the expected future consequences of that action.

The objective is to minimize accumulated race-time cost while satisfying the terminal energy reserve and battery voltage constraints.

Its defining feature is that energy conservation is allocated dynamically across the race rather than through a fixed schedule.

The mathematical optimizer provides the sequential decision-making framework. The telemetry-derived transition model provides the estimated physical consequences of each action. The battery model enforces voltage feasibility.

The central engineering challenge is therefore not simply solving the Bellman equation. It is ensuring that the estimated action-dependent time, energy and voltage transitions accurately represent the vehicle.

**In essence: the controller seeks the fastest feasible way to spend the available battery energy over the entire endurance race.**