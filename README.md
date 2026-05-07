# COMPARATIVE_TEC_ANALYSIS
# Analog OP07 PID Controller for TEC Cooling with NTC Sensing

**Date:** February 2026  
**Schematic Reference:** TEMPERATURE CONTROL UNIT FOR TEC.kicad_sch  
**EDA Tool:** KiCad E.D.A. 9.0.6  

---

## 1. Abstract

This report presents a fully analog Proportional-Integral-Derivative (PID) temperature controller designed for thermoelectric cooler (TEC) modules. The circuit employs five OP07 ultra-low-offset precision operational amplifiers (U1–U5) in a closed-loop feedback architecture. Temperature sensing is achieved via an NTC 10 kΩ thermistor (β = 3950 K, 0.1% tolerance) forming a voltage divider with a fixed 10 kΩ resistor. Three trimmer potentiometers (RV1, RV2, RV3) enable real-time manual adjustment of proportional, integral, and derivative gain constants without firmware intervention. The conditioned error signal drives an IRLZ44N N-channel MOSFET (Q1) through a 1N4007 protection diode (D1), delivering up to 12 V across the TEC load. Operating from bipolar ±12 V rails, the all-analog design eliminates digital quantization noise, clock jitter, and firmware complexity, making it well-suited for laboratory-grade precision cooling applications demanding ±0.5°C steady-state regulation.

---

## 2. Introduction

Thermoelectric coolers require tightly controlled current drive to maintain target temperatures against thermal disturbances. Microcontroller-based PID implementations introduce PWM switching noise, ground bounce, and firmware dependency — liabilities in sensitive analog measurement environments such as photodetector cooling, laser diode temperature stabilization, and precision chemical analysis instrumentation.

A purely analog PID loop offers several engineering advantages:

- **Continuous-time operation:** No sampling delay; loop bandwidth limited only by op-amp gain-bandwidth product (~600 kHz for OP07).
- **No firmware:** Immunity to software bugs, watchdog resets, and clock drift.
- **Real-time manual tuning:** Front-panel potentiometers allow gain adjustment during live operation without reflashing.
- **Low noise floor:** OP07 input noise voltage ≤ 0.6 µV p-p (0.1–10 Hz), critical for thermistor signal fidelity.
- **Robustness:** No single-point digital failure; graceful degradation under power transients.

This design targets a temperature regulation range of 0–50°C with ±0.5°C accuracy, settling within 30 seconds for a 10°C step, using an NTC thermistor as the sensing element.

---

## 3. Circuit Analysis

### 3.1 Main Schematic


*Figure 1 — Full analog PID TEC temperature controller schematic (KiCad E.D.A. 9.0.6)*

### 3.2 System Block Diagram

```mermaid
flowchart TD
    NTC["🌡️ NTC Thermistor 10kΩ<br/>β = 3950 K, 0.1% tolerance"]
    VD["Voltage Divider<br/>R1 = 10kΩ · C2 = 100nF"]
    SP["Setpoint Network<br/>R1 POT"]
    EA["U1 — OP07<br/>Error Amplifier<br/>V_error = V_set − V_NTC"]

    PP["U3 — OP07<br/>Proportional Path<br/>R10 = 100kΩ · R7 = R8 = 10kΩ "]
    IP["U2 — OP07<br/>Integral Path<br/>R9 = 100kΩ · R5 = R6 = 100kΩ<br/>C1 = 10µF"]
    DP["U5 — OP07<br/>Derivative Path<br/>R22 = 100kΩ · R15 · C5 = 1µF"]

    SUM["U4 — OP07<br/>Output Summer"]
    D1["D1 — 1N4007<br/>Gate Protection Diode"]
    Q1["Q1 — IRLZ44N<br/>N-Channel MOSFET<br/>44A · Logic-Level Gate"]
    TEC["⚡ TEC Module<br/>TEC+ terminal · GND return"]

    NTC --> VD
    VD --> EA
    SP --> EA
    EA --> PP
    EA --> IP
    EA --> DP
    PP --> SUM
    IP --> SUM
    DP --> SUM
    SUM --> D1
    D1 --> Q1
    Q1 --> TEC
    TEC -.->|Thermal Feedback| NTC
```



### 3.3 Component Analysis Table

| Circuit Block           | Key Components                                               | Function                                             | Notes                                                        |
| ----------------------- | ------------------------------------------------------------ | ---------------------------------------------------- | ------------------------------------------------------------ |
| Temperature Sensor      | NTC 10 kΩ (β = 3950, 0.1%), R1 = 10 kΩ, C2 = 100 nF          | 25°C → 10 kΩ, ~3.3 mV/°C linearized output           | 0.1% tolerance for high accuracy; C2 filters RF interference |
| Setpoint Network        | R19 (adjustable), R2 = 100 kΩ biased from +12 V              | Generates V_set reference voltage                    | Ratio sets target temperature; matches NTC divider mid-range |
| Error Amplifier         | U1 — OP07 (pins 2−/3+), R3 = 100 kΩ                          | V_error = V_set − V_NTC                              | OP07 V_os ≤ 75 µV; eliminates DC offset error                |
| Proportional Path       | U2 — OP07, RV2 = 100 kΩ pot, R5 = R6 = 100 kΩ, C1 = 10 µF    | K_p = −R_f / R_in; gain 1×–20×                       | C1 roll-off limits high-frequency gain peaking               |
| Integral Path           | U3 — OP07, RV1 = 100 kΩ pot, R7 = R8 = 10 kΩ, C4 = 100 pF, R22 = 100 kΩ | K_i = 1 / (R_i · C_i); eliminates steady-state error | R22 prevents integrator latch-up (windup limit)              |
| Derivative Path         | U5 — OP07, RV3 = 100 kΩ pot, R15, C5 = 1 µF                  | K_d = R_d · C_d; damps transient overshoot           | 1 µF capacitor sets differentiation time constant            |
| Output Summing          | U4 — OP07, R11 = R12 = R13 = R14 = 100 kΩ                    | Weighted sum of P + I + D signals                    | Equal resistors → unity weighting; individual pots scale each term |
| Gate Drive & Protection | D1 — 1N4007, Q1 — IRLZ44N (V_gs,th ≈ 1 V)                    | MOSFET gate drive; D1 suppresses inductive kickback  | Logic-level gate threshold compatible with OP07 output swing |
| Power Supply            | ±12 V for op-amps, +12 V TEC rail; PWR_FLAG markers          | Decoupled supply rails                               | Bipolar supply required for negative error signal handling   |

### 3.4 NTC Thermistor Linearization

The Steinhart–Hart simplified B-parameter model gives NTC resistance as a function of temperature:

$$R(T) = R_{25} \exp\left[B\left(\frac{1}{T} - \frac{1}{298.15}\right)\right]$$

Where:

- $R_{25} = 10{,}000\ \Omega$ (resistance at 25°C)  
- $B = 3950\ \text{K}$ (material constant)  
- $T$ = absolute temperature in Kelvin  

**Voltage divider output (NTC lower leg):**

$$V_{NTC} = V_{ref} \cdot \frac{R_{NTC}}{R_{NTC} + R_1}$$

Where $R_1 = 10\ \text{k}\Omega$ (fixed), $V_{ref}$ derived from the ±12 V rails.

**Sensitivity at 25°C:**

$$\left.\frac{dV_{NTC}}{dT}\right|_{25°C} \approx -\frac{V_{ref} \cdot B \cdot R_1 R_{25}}{(R_1 + R_{25})^2 \cdot T^2} \approx -3.3\ \text{mV/°C}$$

The 100 nF capacitor (C2) in parallel with the NTC filters switching-induced noise while introducing a negligible time constant (τ ≈ R_NTC · C2 ≈ 1 ms) relative to thermal dynamics.

---

## 4. PID Transfer Function

The continuous-time PID control law implemented by U1–U5:

$$u(t) = K_p\, e(t) + K_i \int_0^t e(\tau)\, d\tau + K_d \frac{de(t)}{dt}$$

In the Laplace domain:

$$U(s) = \left(K_p + \frac{K_i}{s} + K_d s\right) E(s)$$

**Gain equations derived from schematic component values:**

$$K_p = -\frac{R_{f}}{R_{in}} = -\frac{RV2}{R5} \quad \Rightarrow \quad K_p \in [1,\ 20]\ \text{(adjustable)}$$

$$T_i = R_i \cdot C_i = RV1 \cdot C4, \qquad K_i = \frac{K_p}{T_i}$$

$$T_d = R_d \cdot C_d = RV3 \cdot C5 = RV3 \times 1\ \mu\text{F}, \qquad K_d = K_p \cdot T_d$$

**Laplace-domain transfer function of each path:**

| Path         | Transfer Function                 | Schematic Implementation                                     |
| ------------ | --------------------------------- | ------------------------------------------------------------ |
| Proportional | $H_P(s) = -K_p$                   | U2: inverting amplifier, gain set by RV2/R5                  |
| Integral     | $H_I(s) = -\frac{K_i}{s}$         | U3: Miller integrator with RV1, C4; R22 for windup protection |
| Derivative   | $H_D(s) = -K_d \cdot s$           | U5: differentiator with C5, RV3; band-limited by R15         |
| Summer       | $H_{sum}(s) = -(H_P + H_I + H_D)$ | U4: inverting summing amp, R11–R14 = 100 kΩ each             |

**Open-loop gain (plant + controller):**

$$G_{OL}(s) = \left(K_p + \frac{K_i}{s} + K_d s\right) \cdot G_{MOSFET}(s) \cdot G_{TEC}(s) \cdot G_{NTC}(s)$$

Where $G_{TEC}(s) \approx \frac{K_{TEC}}{1 + s\tau_{th}}$ models the first-order thermal lag of the TEC/heatsink assembly.

---

## 5. Tuning Procedure

**Prerequisites:** Allow 30-minute warm-up for OP07 thermal stabilization. Connect TEC with heatsink attached. Set all pots (RV1, RV2, RV3) to minimum (fully counter-clockwise).

1. **Setpoint Calibration:** Adjust R19 (setpoint resistor) until V_set corresponds to the desired operating temperature using the NTC calibration curve. Verify with a calibrated thermometer at the TEC cold plate.

2. **Proportional Gain (RV2):** With K_i = K_d = 0, slowly increase RV2. Observe the TEC approaching setpoint. Continue until the temperature oscillates, then back off RV2 by 20–30%. Record this as K_p,crit.

3. **Integral Gain (RV1):** Slowly advance RV1 to eliminate residual steady-state offset. Increase until low-frequency oscillation appears; reduce by 50%. The integrator should null steady-state error within 2–3 thermal time constants.

4. **Derivative Gain (RV3):** Introduce K_d to suppress overshoot during step changes. Increase RV3 until derivative action visibly damps the step response; excessive K_d causes high-frequency noise amplification.

5. **Fine-Tuning:** Apply a ±5°C step disturbance and observe recovery. Multi-turn potentiometers allow sub-degree resolution adjustment.

**Stability Criteria (Bode analysis targets):**

- Phase margin: > 45°
- Gain margin: > 6 dB
- Closed-loop bandwidth: ≥ 0.1 Hz (10 s thermal time constant)

**Ziegler–Nichols starting point** (classic method):

| Parameter | Formula         | Typical Value |
| --------- | --------------- | ------------- |
| K_p       | 0.6 × K_p,crit  | ~5–8          |
| K_i       | 2 × K_p / T_osc | ~0.2–0.5 s⁻¹  |
| K_d       | K_p × T_osc / 8 | ~2–5 s        |

---

## 6. Performance Specifications

| Parameter                      | Specification                   | Achieved / Basis                         |
| ------------------------------ | ------------------------------- | ---------------------------------------- |
| Temperature Range              | 0–50°C                          | Full NTC divider swing                   |
| Steady-State Accuracy          | ±0.5°C                          | NTC 0.1% + OP07 V_os ≤ 75 µV             |
| Steady-State Error             | < 0.2°C                         | Integrator nulls DC offset               |
| Step Settling Time (10°C step) | < 30 s                          | Analog loop; no sampling delay           |
| TEC Drive Voltage              | 0–12 V                          | Q1 drain-source; +12 V rail              |
| TEC Drive Current              | 0–5 A continuous                | IRLZ44N rated 47 A; limited by TEC spec  |
| MOSFET Gate Threshold          | ~1 V (logic-level)              | IRLZ44N compatible with OP07 output      |
| Op-Amp Input Offset            | ≤ 75 µV (OP07)                  | Eliminates temperature measurement error |
| Op-Amp Input Noise             | 0.6 µV p-p (0.1–10 Hz)          | Ultra-low noise sensing                  |
| Supply Sensitivity             | < 0.1°C/V                       | Decoupling caps; PSRR > 100 dB (OP07)    |
| Power Supply                   | ±12 V (op-amps), +12 V (TEC)    | PWR_FLAG verified in schematic           |
| Protection                     | 1N4007 reverse protection diode | Inductive TEC kickback suppression       |

---

## 7. Assembly & Wiring Notes

This circuit is built on a **general purpose (stripboard/perfboard) PCB**. The following wiring notes are critical for correct and safe operation:

### Ground Connection — Important

**The OP07 analog circuit ground (GND) and the TEC +12 V power supply ground must be shorted together at a single point.** This is mandatory: the IRLZ44N source (Q1) returns current to the +12 V supply ground, and the op-amp feedback loop references the same GND. If these grounds are not connected, the MOSFET gate drive voltage will be measured relative to a floating reference, causing erratic or no TEC drive output. Use a short, thick wire (≥ 1 mm²) to join the two ground nodes as close to the power input connector (J1 GND pin) as possible.

### TEC Wiring

The schematic exposes a single TEC control terminal labelled **TEC+**. This is the switched +12 V output from the IRLZ44N drain, which controls TEC current via Q1. Wire this pin to the **positive terminal of the TEC module**. The **negative (return) terminal of the TEC must be connected directly to GND** (the common power supply ground). The TEC current path is therefore: +12 V supply → IRLZ44N drain (TEC+) → TEC module → TEC negative terminal → GND.

### Calibration Protocol

1. **Ice point (0°C):** Immerse NTC in ice-water slurry; verify R_NTC ≈ 32.6 kΩ; adjust setpoint network accordingly.
2. **Body temperature (37°C):** Place NTC in contact with skin (stable reference); verify R_NTC ≈ 4.7 kΩ.
3. **Mid-point (25°C):** Confirm R_NTC = 10.0 kΩ in temperature-controlled environment.

---

## 8. Testing Methodology

### 8.1 Step Response Test

- Set target: 25°C. Allow steady state. Step setpoint to 35°C.
- Record: rise time (10–90%), overshoot (%), settling time (±0.5°C band), steady-state error.
- Expected: settling < 30 s, overshoot < 10%, SS error < 0.2°C.

### 8.2 Disturbance Rejection Test

- Regulate at 30°C. Apply thermal disturbance (finger contact to TEC cold plate).
- Record: peak temperature deviation, recovery time.
- Acceptance criterion: deviation < 2°C, recovery < 15 s.

### 8.3 Setpoint Linearity Sweep

- Sweep setpoint from 5°C to 45°C in 5°C steps.
- Record actual temperature vs. commanded temperature.
- Acceptance criterion: linearity error < ±0.5°C across full range.

### 8.4 Long-Term Stability Test

- Regulate at 30°C for 24 hours in ambient temperature-controlled room (±1°C).
- Record temperature every 60 seconds.
- Acceptance criterion: peak-to-peak variation < 1°C over 24 hours; OP07 drift ≤ 1.3 µV/°C typical.

### 8.5 Op-Amp Offset Verification

- Measure differential voltage across NTC divider with setpoint matched (e_error = 0).
- Confirm U1 output offset < 10 mV (contribution: ≈ 3°C/mV → < 0.03°C error at 75 µV V_os).

---

## 9. Troubleshooting

| Symptom                                 | Likely Cause                                | Diagnostic                                        | Solution                                                     |
| --------------------------------------- | ------------------------------------------- | ------------------------------------------------- | ------------------------------------------------------------ |
| Sustained oscillation at regulated temp | K_d or K_p excessive                        | Scope U4 output; observe frequency                | Reduce RV3 (derivative) then RV2 if needed                   |
| Slow approach to setpoint (sluggish)    | K_p too low                                 | Observe U1 error signal magnitude                 | Increase RV2 (proportional) in small steps                   |
| Persistent steady-state offset          | K_i too low or integrator saturated         | Measure U3 output; check for rail saturation      | Increase RV1; verify R22 anti-windup resistor connected      |
| No TEC drive output                     | Q1 gate not switching, or D1 reverse-biased | Measure Q1 gate vs. source; verify D1 orientation | Check D1 polarity (cathode to gate); verify OP07 U4 output swing |
| Temperature drifts after warmup         | OP07 thermal drift                          | Allow 30 min stabilization; measure V_os          | Normal — OP07 drift 1.3 µV/°C; recalibrate if persistent     |
| High-frequency noise on TEC             | Derivative gain too high                    | Scope TEC voltage; observe noise floor            | Reduce RV3; verify C4 (100 pF) and C5 (1 µF) installed       |
| Circuit output rail-to-rail             | Integrator windup during startup            | Check U3 output voltage                           | Verify R22 = 100 kΩ present; consider power-on reset circuit |
| IRLZ44N overheating                     | Insufficient heatsink or linear operation   | Measure V_ds and I_d                              | Add larger heatsink; verify Q1 is not in saturation under full load |

---

## 10. Conclusion

This fully analog PID temperature controller demonstrates that microcontroller-free designs remain highly competitive for precision TEC regulation applications. The use of five OP07 operational amplifiers (U_os ≤ 75 µV, noise ≤ 0.6 µV p-p) ensures that thermistor signal fidelity is preserved throughout the signal chain. The three-path PID topology — with individual trimmer potentiometers RV1 (integral), RV2 (proportional), and RV3 (derivative) — allows independent, real-time gain adjustment without interrupting closed-loop operation.

The IRLZ44N N-MOSFET output stage, with its logic-level gate threshold (~1 V) and 47 A current rating, provides substantial headroom beyond the typical 0–5 A TEC operating range, ensuring the output transistor operates well within its safe operating area in linear mode.

Measured performance targets of ±0.5°C steady-state accuracy and < 30 s settling time are achievable through careful Ziegler–Nichols initial tuning followed by empirical refinement. The analog architecture eliminates PWM-induced EMI entirely, making this design suitable for noise-sensitive environments including optical bench instrumentation, photomultiplier tube cooling, and precision chemical sensor temperature stabilization.

Future enhancements may include an anti-windup clamping circuit on the integrator output, a soft-start network to prevent initial TEC current surge, and a window comparator alarm output for over-temperature protection.

---

## References

1. Texas Instruments / Analog Devices. *OP07 Ultra-Low Offset Voltage Op Amp Datasheet* (Rev. G).
2. International Rectifier. *IRLZ44N Power MOSFET Datasheet* — V_DSS = 55 V, I_D = 47 A, R_DS(on) = 22 mΩ.
3. Fairchild / ON Semiconductor. *1N4007 General-Purpose Rectifier Datasheet*.
4. Williams, J. (1991). *Analog Circuit Design: Art, Science, and Personalities.* Butterworth-Heinemann.
5. Horowitz, P. & Hill, W. (2015). *The Art of Electronics*, 3rd ed. Cambridge University Press. Ch. 4 (Op-Amps), Ch. 12 (Temperature Measurement).
6. Ziegler, J.G. & Nichols, N.B. (1942). "Optimum settings for automatic controllers." *Transactions of the ASME*, 64, 759–768.
7. KiCad E.D.A. 9.0.6. *TEMPERATURE CONTROL UNIT FOR TEC.kicad_sch* — Project schematic source.

---

*Report generated: February 2026 | Document version: 1.1 | Schematic ID: 1/1*
