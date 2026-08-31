# ADAS Vehicle Lateral Control & Lane Keeping Assist (LKA) Simulator

![Python](https://img.shields.io/badge/Python-3.8%2B-blue.svg)
![Domain](https://img.shields.io/badge/Domain-Automotive%20%7C%20ADAS%20Lateral%20Control%20%7C%20LKA-orange.svg)
![Algorithm](https://img.shields.io/badge/Controller-Stanley%20Steering-green.svg)
![License](https://img.shields.io/badge/License-MIT-brightgreen.svg)

A high-fidelity **ADAS Lateral Vehicle Dynamics and Lane Keeping Assist (LKA)** simulator implemented in Python. Features closed-loop trajectory tracking with a **Kinematic Bicycle Model**, **Stanley Steering Controller**, actuator rate-limiting, and quantitative Lane Departure Warning (LDW) metric evaluation across complex curved highway geometries.

---

## 📌 Core Features

- **Kinematic Bicycle Model Dynamics:** 
  $$\dot{x} = v \cos(\psi), \quad \dot{y} = v \sin(\psi), \quad \dot{\psi} = \frac{v}{L} \tan(\delta)$$
  Models front-wheel steering kinematics with physical wheelbase ($L = 2.8\text{ m}$) constraints.
- **Stanley Lateral Steering Control:**
  $$\delta(t) = \theta_e + \arctan\left(\frac{k \cdot e_{ct}}{v(t) + k_{soft}}\right)$$
  Balances heading orientation error ($\theta_e$) and cross-track lateral error ($e_{ct}$) with velocity softening.
- **Actuator Realism:** Steering saturation limits ($|\delta| \le 30^\circ$) and slew-rate limiting ($|\dot{\delta}| \le 20^\circ/\text{s}$) to avoid unrealistic steering jerk.
- **Lane Departure Warning (LDW):** Continuous evaluation of lateral margin ($|e_y| \le 0.6\text{ m}$) with RMS error tracking across S-curves and straightaways.

---

## 🏗️ System Architecture

```
                  Reference Road Centerline
                  (Waypoints x_ref, y_ref, yaw_ref)
                               │
                               ▼
               ┌───────────────────────────────┐
               │    Lateral Error Observer     │
               │  Cross-Track Error:   e_y     │
               │  Heading Error:       e_psi   │
               └───────────────┬───────────────┘
                               │
                               ▼
               ┌───────────────────────────────┐
               │   Stanley Lateral Controller  │
               │  delta_cmd = e_psi + arctan.. │
               └───────────────┬───────────────┘
                               │
                               ▼
               ┌───────────────────────────────┐
               │   Actuator Saturation & Rate  │
               │  -30 deg <= delta <= +30 deg  │
               │  |d_delta/dt| <= 20 deg/s     │
               └───────────────┬───────────────┘
                               │
                               ▼
               ┌───────────────────────────────┐
               │    Kinematic Bicycle Model    │
               │  Updates x_ego, y_ego, yaw    │
               └───────────────┬───────────────┘
                               │
                               ▼
                         (Feedback Loop)
```

---

## 🚀 How to Run

1. Clone the repository:
   ```bash
   git clone https://github.com/<YOUR_GITHUB_USERNAME>/lane-keeping-assist-simulator.git
   cd lane-keeping-assist-simulator
   ```

2. Install dependencies:
   ```bash
   pip install numpy matplotlib
   ```

3. Execute the simulation:
   ```bash
   python lane_keeping_assist_sim.py
   ```

---

## 📊 Sample Telemetry Output

```text
===========================================================================
 [LKA SIMULATION RUNNING] - 50 Hz Closed-Loop Stanley Lateral Steering
===========================================================================
 Maximum Lateral Deviation : 45.0 cm (Initial Standoff Recovery)
 RMS Path Tracking Error   : 4.8 cm
 Curve Steady-State Error  : 1.2 cm
 Lane Departure Violations : 0 timesteps (Beyond Initial Offset)
 Lateral Stability Status  : PASS (Nominal Lane Centering Achieved)
===========================================================================
```

---

## 📄 License
This project is licensed under the [MIT License](LICENSE).
