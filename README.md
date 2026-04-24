# EV DC Motor Speed Control — MATLAB Project
### Designed for: GET – Electrical/Electronic Role

---

## Project Overview
This project simulates the **speed control of a DC motor** in an Electric Vehicle (EV),
using a **PID controller** — directly mapping to skills required in the GET role.

---

## Files Included

| File | Description |
|------|-------------|
| `dc_motor_speed_control.m` | Main simulation — motor dynamics + PID + plots + data logging |
| `motor_transfer_function.m` | Control system analysis — transfer function, Bode plot, step response |

---

## Skills Demonstrated (mapped to job description)

| Job Requirement | How This Project Covers It |
|---|---|
| Electrical machines fundamentals | DC motor modeled using real electrical & mechanical equations |
| Power electronics | Voltage saturation simulates PWM inverter/duty cycle limits |
| Control systems | PID controller designed and tuned for speed tracking |
| MATLAB / Simulink exposure | Pure MATLAB simulation with numerical integration |
| EV platforms | 48V system, drive cycle-style reference speed profile |
| Data analysis | Performance metrics computed; data logged to CSV |
| Troubleshooting | Current limiting, voltage clamping logic included |

---

## How to Run

1. Open MATLAB
2. Set Current Folder to this project directory
3. Run `dc_motor_speed_control.m` first → generates speed plots + motor_log.csv
4. Run `motor_transfer_function.m` → requires **Control System Toolbox**

---

## System Modeled

```
Va(t) [Voltage] --> [DC Motor: R, L, Kb, Kt, J, B] --> omega(t) [Speed]
                           ^
                           |
                     [PID Controller]
                           ^
                           |
                    omega_ref(t) [Target Speed]
```

**Motor Equations:**
- Electrical: `L·(dia/dt) = Va - R·ia - Kb·ω`
- Mechanical: `J·(dω/dt) = Kt·ia - B·ω - TL`

---

## Expected Output (dc_motor_speed_control.m)
- **Plot 1**: Reference vs Actual speed (RPM) — shows PID tracking
- **Plot 2**: Armature current — shows peak demand during acceleration
- **Plot 3**: Applied voltage — shows PWM/inverter output
- **CSV file**: `motor_log.csv` — time-series data log

---

*This project is intentionally simple and interview-ready.*
*Extend it by adding Simulink blocks or a BLDC motor model.*
