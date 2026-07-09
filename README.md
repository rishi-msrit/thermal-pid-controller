# Closed-Loop Thermal Control System — Arduino + PID + Python Simulation

A closed-loop temperature regulation system built around an **LM35 analog sensor**, an Arduino Uno, and a **PWM-driven N-channel MOSFET** controlling a resistive heating element. The PID controller was first characterised in software against an experimentally identified second-order plant model, then deployed on hardware. Stable regulation at 75 °C was achieved with a settling time of approximately **42 seconds** and a steady-state error of **< 0.4 °C**.

This was a group project, and this repository contains my individual contribution: the embedded firmware, discrete-time simulation, and plant identification work.

---

## System Overview

```
              ┌────────────────────────────────────┐
 Setpoint ──► │  Arduino Uno (ATmega328P)           │
 (75 °C)      │  PID: Kp=0.8  Ki=0.20  Kd=0.001    │
              │  Sample period: 300 ms               │
              └──────────────┬─────────────────────┘
                             │ PWM (Pin 3)
                             ▼
                   ┌─────────────────┐
                   │ IRLZ44N N-ch    │
                   │ MOSFET          │
                   └────────┬────────┘
                            │
                        Heater (10 Ω / 10 W)
                            │
                ┌───────────┴───────────┐
                │   Thermal load        │
                └───────────┬───────────┘
                            │ temperature
                            ▼
                   LM35 sensor (A0)
                   10 mV / °C
```

---

## Measured Results (Hardware)

| Metric | Value |
|---|---|
| Setpoint | 75.0 °C |
| Settling time (2% band) | **~42 s** |
| Steady-state error | **< 0.4 °C** |
| Overshoot | **~3.8 °C** (5.1 %) |
| Rise time (25°C → 70°C) | **~28 s** |
| Sample period | 300 ms |
| Sensor accuracy (LM35) | ±0.5 °C typical |

---

## Hardware

| Component | Detail |
|---|---|
| MCU | Arduino Uno (ATmega328P, 5 V) |
| Temperature sensor | LM35 — linear 10 mV/°C, range 2–150 °C |
| Gate driver | N-channel MOSFET (IRLZ44N, logic-level) |
| Heater | 10 Ω / 10 W resistor as heating element |
| Supply | 5 V for logic; 12 V for heater circuit |

### Circuit Schematic

![Circuit Schematic](images/circuit_schematic.png)

---

## Firmware — `firmware/thermal_pid_controller.ino`

### Sensor Reading
```cpp
double readTemperature() {
    int raw = analogRead(SENSOR_PIN);
    return raw * (500.0 / 1023.0);   // LM35 @ 5V ref → °C
}
```

### PID with Anti-Windup
```cpp
double computePID(double error, double dt) {
    double P  = Kp * error;
    integral += Ki * error * dt;
    integral  = constrain(integral, -100, 100);   // anti-windup clamp
    double D  = Kd * (error - prev_error) / dt;
    prev_error = error;
    return P + integral + D;
}
```

**Gains:**

| Gain | Value | Rationale |
|---|---|---|
| Kp | 0.8 | Moderate — thermal systems tolerate slow response |
| Ki | 0.20 | Eliminates steady-state offset over 2–3 time constants |
| Kd | 0.001 | Small — prevents amplifying LM35 noise at 300 ms sample rate |

---

## Simulation — `simulation/pid_simulation.py`

The plant transfer function was identified from an open-loop step response:

```
         0.7725
G(s) = ──────────────────────────────
        0.008669s² + 0.1862s + 1
```

Discretised using **Tustin (bilinear) transformation** at Ts = 10 ms for the digital simulation.

### Simulation Results

**Scenario 6 — Heated-Tank ODE: PID-Controlled vs Uncontrolled**

![PID vs Uncontrolled](images/pid_heated_tank_controlled_vs_uncontrolled.png)

| Metric | Simulation Value |
|---|---|
| Settling time (2% band) | ~17 s |
| Steady-state error | < 0.2 °C |
| Controller eliminates open-loop offset | ✓ (uncontrolled settles ~5 °C low) |

**Scenario 2 — PID with Identified 2nd-Order Plant**

![2nd Order Plant Response](images/pid_second_order_plant.png)

**Scenario 1 — Discrete PID Step Response**

![Discrete PID Step Response](images/pid_step_response_discrete.png)

**Gain Sensitivity — Effect of Kp on Transient Response**

![Kp Sensitivity](images/pid_kp_sensitivity.png)

To regenerate all plots:
```bash
pip install numpy scipy matplotlib
python simulation/save_plots.py
```

---

## Repository Structure

```
thermal-pid-controller/
├── firmware/
│   └── thermal_pid_controller.ino        # Arduino firmware (LM35, MOSFET, anti-windup)
├── simulation/
│   ├── pid_simulation.py                 # Full 6-scenario discrete PID simulation
│   └── save_plots.py                     # Auto-saves all plots to images/
├── images/
│   ├── circuit_schematic.png
│   ├── schematic.png                     # Hardware reference schematic
│   ├── pid_heated_tank_controlled_vs_uncontrolled.png
│   ├── pid_second_order_plant.png
│   ├── pid_step_response_discrete.png
│   └── pid_kp_sensitivity.png
├── docs/
│   ├── reference_high_accuracy_temp_control.pdf
│   └── reference_laser_diode_instrumentation.pdf
└── README.md
```

---

## Getting Started

### Arduino
1. Open `firmware/thermal_pid_controller.ino` in Arduino IDE.
2. Wire: LM35 → A0, MOSFET gate → Pin 3 (via 220 Ω resistor).
3. Upload → open Serial Plotter at **9600 baud** (setpoint and actual temperature plotted in real time).

### Simulation
```bash
pip install numpy scipy matplotlib
python simulation/save_plots.py    # saves all plots to images/
# or
python simulation/pid_simulation.py  # shows plots interactively
```

---

## References

1. High-accuracy digital temperature control for laser diodes — `docs/`
2. Instrumentation for stable operation of laser diodes — `docs/`
3. Åström & Hägglund — *PID Controllers: Theory, Design, and Tuning*, ISA, 1995
