# Inverted Pendulum on a Cart – Discrete-Time Cascade Control

![MATLAB](https://img.shields.io/badge/MATLAB%20%2F%20Simulink-R2023a-e16737)
![Arduino](https://img.shields.io/badge/Arduino-Mega-00979D?logo=arduino&logoColor=white)
![Control](https://img.shields.io/badge/Control-root%20locus%20%7C%20cascade%20%7C%20discrete%20time-1f4e79)

Stabilization of an **inverted pendulum mounted on a cart** that moves along a rail. The pendulum is kept upright, and the cart is brought back to the middle of the rail, by a **discrete-time cascade controller** designed in MATLAB, verified in Simulink and implemented on an **Arduino** that drives the real system.

<p align="center">
  <img src="docs/images/real_system.gif" width="520" alt="Real system: the pendulum is kept upright while it is pushed">
  <br><em>The real system keeps the pendulum upright and recovers when it is pushed.</em>
</p>

> Experimental project (*tesina sperimentale*) for the CTRL2 control course, Bachelor's degree in Automation Engineering, University of Bologna.

---

## Contents

- [Repository structure](#repository-structure)
- [How to use the code](#how-to-use-the-code)
- [Model](#model)
- [Control design](#control-design)
- [Simulation (Simulink)](#simulation-simulink)
- [Real system (Arduino)](#real-system-arduino)

---

## Repository structure

```
.
├── simulation/
│   ├── TesiSperimentaleDEF.m              # Model, controller design, discretization (run first)
│   ├── returnArduinoCode.m                # Helper called by the script: prints coefficients in Arduino syntax
│   └── slx_Pendulum_Discreto_Cascade.slx  # Simulink model of the closed loop
├── arduino/
│   └── sketch_jun4a/sketch_jun4a.ino      # Firmware that controls the real system
└── docs/images/
```

| Part | What it does | Tool |
|---|---|---|
| `simulation/` | Linear model, design of the two controllers, Tustin discretization, closed-loop simulation on the **nonlinear** model | MATLAB + Simulink R2023a (Control System Toolbox) |
| `arduino/` | Reads the sensors, runs the cascade controller every 2 ms and sends the speed command to the motor | Arduino IDE, Arduino Mega |

---

## How to use the code

### Simulation

```mermaid
flowchart LR
    A["Open MATLAB R2023a<br/>in simulation/"] --> B["Run TesiSperimentaleDEF.m<br/>(creates all the workspace variables)"]
    B --> C["Open slx_Pendulum_Discreto_Cascade.slx"]
    C --> D["Run the simulation (30 s)<br/>→ scopes + pendulum animation"]
```

The script must run first: the Simulink model reads every parameter, initial condition and controller matrix from the MATLAB workspace. The script also prints the transfer functions of the plant and copies the discrete coefficients to the clipboard.

| Setting in `TesiSperimentaleDEF.m` | Variable | Default |
|---|---|---|
| Sampling time | `Ts` | 0.002 s |
| Initial pendulum angle | `init_theta0` | π/12 (15°) |
| Initial cart position / speed | `init_x0`, `init_v0` | −1 m, 0 |
| Cart position reference | `init_positionRef` | 0 m |
| Angle reference | `init_thetaRef` | 0 rad (upright) |
| Angle controller gain | `f_K_angle_Gain` | 357 |
| Position controller gain | `cascade_f_K_position_Gain` | 0.34 |
| Physical parameters | `p_M`, `p_ma`, `p_mb`, `p_l`, `p_b`, … | see [Model](#model) |

### Real system

```mermaid
flowchart LR
    A["Open arduino/sketch_jun4a<br/>in the Arduino IDE"] --> B["Board: Arduino Mega<br/>(uses Serial2, Serial3, SPI)"]
    B --> C["Upload"]
    C --> D["Cart homes on the black switch,<br/>then moves to the middle of the rail"]
    D --> E["Lift the pendulum upright by hand<br/>(within ±5°): control starts"]
```

**Hardware connections used by the sketch**

| Signal | Interface | Details |
|---|---|---|
| Cart position | AMT22 absolute encoder on SPI (CS pin 10, MOSI 51, MISO 50, SCLK 52) | 12-bit, turns counted in software; `CONST = 0.0208` cm per degree |
| Pendulum angle | `Serial2`, 57 600 baud | Encoder counts 0–4096 (0–360°) sent by the encoder board; 180° = upright |
| Motor speed command | `Serial3`, 19 200 baud | Steps per second, saturated at ±8000 |
| Rail end switches | Analog pins A3 (black), A1 (white) | Active above 600 |
| Debug output | `Serial`, 57 600 baud | Cart position, position error, position controller output |

The rail is 150 cm long; the cart is regulated to **75 cm**, the middle.

---

## Model

Cart of mass $M$ on a rail with viscous friction $\beta$, carrying a rod (mass $m_a$, length $l$) with a mass $m_b$ at its tip. The input is the force $F$ on the cart. The equations come from Lagrange's method and are linearized around the upright position $\theta = 0$.

| Parameter | Symbol | Value |
|---|---|---|
| Cart mass | $M$ | 0.61 kg |
| Rod mass / length | $m_a$, $l$ | 0.116 kg, 0.45 m |
| Tip mass | $m_b$ | 0.05 kg |
| Rod inertia | $J_a = m_a l^2/12$ | 1.96·10⁻³ kg·m² |
| Viscous friction | $\beta$ | 0.1 N·s/m |
| Spring | $k$ | 0 (not present) |

State $x = [x_c,\ \theta,\ \dot x_c,\ \dot\theta]^\top$, input $F$. The linearized model has poles at $0$, $-0.13$, $-5.67$ and **$+5.64$**: the upright position is unstable.

| Transfer function | Expression |
|---|---|
| Force → angle | $G_\theta(s) = \dfrac{-4.20\, s}{(s-5.64)(s+5.67)(s+0.13)}$ |
| Force → cart position | $G_x(s) = \dfrac{1.55\,(s+5.15)(s-5.15)}{s\,(s-5.64)(s+5.67)(s+0.13)}$ |
| Angle → cart position | $G_{x\theta}(s) = \dfrac{G_x}{G_\theta} = \dfrac{-0.369\,(s+5.15)(s-5.15)}{s^2}$ |

The cart position has a **non-minimum-phase zero** at $+5.15$: to move the cart one way, the pendulum must first lean the other way. This is why a single loop cannot control both variables, and why a cascade is used.

---

## Control design

```mermaid
flowchart LR
    XR["x_ref"] --> S1(("+<br/>−"))
    S1 --> RP["R_x(s)<br/>position controller"]
    RP -->|"θ_ref"| S2(("+<br/>−"))
    PF["Prefilter"] --> S2
    S2 --> RA["R_θ(s)<br/>angle controller"]
    RA -->|"F"| P["Cart + pendulum"]
    P -->|"θ"| S2
    P -->|"x"| S1
```

| Loop | Controller | Design |
|---|---|---|
| **Inner – angle** | $R_\theta(s) = -357\,\dfrac{(s+3.1)(s+6.8)}{s\,(s+66)}$ | Root locus on $G_\theta$: the integrator removes the steady-state error, the two zeros pull the unstable branch into the left half plane, the pole at −66 makes it proper. The negative sign compensates the negative gain of $G_\theta$. |
| **Prefilter** | $R_{pf}(s) = \dfrac{1}{0.28\,s + 1}$ | First-order filter sized for a 1.2 s settling time ($\tau = 1.2 \cdot 0.7/3$) |
| **Outer – position** | $R_x(s) = 0.34\,\dfrac{s+0.38}{(s+1.5)(s+3.5)}$ | Root-locus tuning on $G_{x\theta}$; its output is the angle reference of the inner loop |

<table>
<tr>
<td><img src="docs/images/rootlocus_angle.png" width="420"><br><em>Root locus of the angle loop</em></td>
<td><img src="docs/images/rootlocus_position.png" width="420"><br><em>Root locus of the position loop</em></td>
</tr>
</table>

### Discretization

Each controller is converted to state space $(A, B, C, D)$ and discretized with the generalized α-method, using **α = 0.5 (Tustin)** and $T_s = 2$ ms:

$$A_\alpha = I + T_s (I - \alpha A T_s)^{-1} A$$
$$B_{\alpha,1} = (1-\alpha)\, T_s (I - \alpha A T_s)^{-1} B, \qquad B_{\alpha,2} = \alpha\, T_s (I - \alpha A T_s)^{-1} B$$

$$x_{k+1} = A_\alpha x_k + B_{\alpha,1} e_k + B_{\alpha,2} e_{k+1}, \qquad u_k = C x_k + D e_k$$

The script computes these matrices for the angle controller (`A_alpha_angle`, …), the position controller (`cascade_A_alpha_position`, …) and the prefilter (`A_pf_alpha`, …). It also computes `c2d(…, Ts)` of each controller, whose coefficients `returnArduinoCode` prints in Arduino syntax.

---

## Simulation (Simulink)

`slx_Pendulum_Discreto_Cascade.slx` closes the loop around the **nonlinear** model of the cart and pendulum, not the linearized one, and reproduces the effects of the digital implementation:

| Element | Purpose |
|---|---|
| *Inverted Pendulum* subsystem | Nonlinear dynamics: mass matrix $M(\theta)$ (MATLAB Function block) and generalized forces, integrated in continuous time |
| *Subsystem* / *Subsystem1* | Discrete angle and position controllers (Tustin matrices, sample time `Ts`) |
| *Prefitro* | Discrete prefilter on the angle reference |
| Quantizers (2π/2¹⁵) | Encoder resolution on the measurements |
| Rate Transition + Unit Delay | Sampling of the measurements and one-step delay of the control action |
| *Animation* | Animation of the cart and pendulum (Simulink `pendan` S-function) |
| Scopes, To Workspace | Angle and position against their references; `y` and `t` saved to the workspace |

The simulation starts with the pendulum at 15° and the cart 1 m from its reference:

<p align="center"><img src="docs/images/sim_angle.png" width="760"><br><em>Pendulum angle (yellow) against its reference (blue).</em></p>

<p align="center"><img src="docs/images/sim_position.png" width="760"><br><em>Cart position (yellow) against its reference (blue).</em></p>

<details>
<summary>Simulink models</summary>

<p align="center"><img src="docs/images/simulink_cascade_model.png" width="900"><br><em>Closed loop with the two controllers.</em></p>
<p align="center"><img src="docs/images/simulink_plant.png" width="760"><br><em>Nonlinear model of the cart and pendulum.</em></p>
</details>

---

## Real system (Arduino)

### State machine

```mermaid
stateDiagram-v2
    [*] --> INIT
    INIT --> RESET: black switch reached
    RESET --> REACH_POSE_BLACK: encoder zeroed
    REACH_POSE_BLACK --> WAIT: cart at 75 cm
    REACH_POSE_WHITE --> WAIT: cart at 75 cm
    WAIT --> CTRL: |angle error| < 5°
    CTRL --> REACH_POSE_WHITE: |angle error| > 25° or white switch
    CTRL --> REACH_POSE_BLACK: black switch
```

| State | Action |
|---|---|
| `INIT` | Homing: move toward the black switch at 2500 steps/s |
| `RESET` | Zero the cart encoder and the position counter |
| `REACH_POSE_BLACK` / `REACH_POSE_WHITE` | Move the cart to the middle of the rail (75 cm) |
| `WAIT` | Motor stopped; when the pendulum is brought within ±5° of upright, clear the controller memories and start |
| `CTRL` | Run the cascade controller; stop and recenter if the angle error exceeds 25° or a rail end is reached |

### Control loop (every 2 ms)

```mermaid
flowchart LR
    A["Read cart encoder (SPI)<br/>and pendulum angle (Serial2)"] --> B["Position error<br/>(75 − x) / 100  [m]"]
    B --> C["Position controller<br/>2nd-order difference eq. → θ_ref"]
    C --> D["Angle error<br/>θ_ref − (180° − θ)  [rad]"]
    D --> E["Angle controller<br/>2nd-order difference eq. → force u"]
    E --> F["Force → speed<br/>v += u / 0.7 · Ts, |v| ≤ 0.9 m/s"]
    F --> G["Speed → steps/s<br/>v / 0.000109375, |·| ≤ 8000"]
    G --> H["Send on Serial3"]
```

Both controllers are second-order and run as difference equations with hard-coded coefficients:

$$u_k = b_0 e_k + b_1 e_{k-1} + b_2 e_{k-2} - a_1 u_{k-1} - a_2 u_{k-2}$$

The motor is speed-controlled, while the controller computes a force. The sketch therefore integrates the force divided by the moving mass (≈ 0.7 kg) over each sample to obtain the speed set-point, which is then converted to motor steps per second (0.109 mm per step).

---

**Author:** Matteo Ribichini
