# 2-Link Manipulator Control System

**Team:** Aura framing<br>
**Course:** Systems Thinking 2025, IIIT Hyderabad

## Description
This project focuses on the modeling and control of a **2-Link Manipulator** using
**PD, PI, and PID controllers**. The system is analyzed using both **MATLAB simulations**
and **Simulink models**, with performance metrics evaluated through torque and trajectory plots.

## Control Objective

Drive the manipulator from initial configuration `q(0) = [0.2, 0.15]ᵀ rad` to desired configuration `q_desired = [0, 0]ᵀ rad` with optimal performance characteristics.

## System Dynamics

The 2-link manipulator is described by the nonlinear dynamics equation:

```
M(q)q̈ + C(q,q̇)q̇ + G(q) = τ
```

Where:
- **q = [q₁, q₂]ᵀ**: Joint angles (rad)
- **M(q)**: Inertia matrix (2×2)
- **C(q,q̇)**: Coriolis and centrifugal forces matrix
- **G(q)**: Gravity vector
- **τ**: Control torque vector

### Inertia Matrix

```
M(q) = [ M₁₁  M₁₂ ]
       [ M₂₁  M₂₂ ]
```

Where:
- M₁₁ = (m₁ + m₂)l₁² + m₂l₂(l₂ + 2l₁cos(q₂))
- M₁₂ = M₂₁ = m₂l₂(l₂ + l₁cos(q₂))
- M₂₂ = m₂l₂²

### Coriolis and Centrifugal Matrix

```
C(q,q̇) = [ -m₂l₁l₂sin(q₂)·q̇₂    -m₂l₁l₂sin(q₂)(q̇₁+q̇₂) ]
          [        0              m₂l₁l₂sin(q₂)·q̇₁       ]
```

### Gravity Vector

```
G(q) = [ m₁l₁g·cos(q₁) + m₂g(l₂cos(q₁+q₂) + l₁cos(q₁)) ]
       [           m₂gl₂cos(q₁+q₂)                      ]
```

## System Parameters

| Parameter | Value | Description |
|-----------|-------|-------------|
| m₁ | 5 kg | Mass of link 1 |
| m₂ | 3 kg | Mass of link 2 |
| l₁ | 0.25 m | Length of link 1 |
| l₂ | 0.15 m | Length of link 2 |
| g | 9.81 m/s² | Gravitational acceleration |
| q₁(0) | 0.2 rad | Initial angle of joint 1 |
| q₂(0) | 0.15 rad | Initial angle of joint 2 |

## Model Customization and Parameter Tuning

The Simulink model provided in this repository is fully configurable and can be
interactively modified to study the system behavior under different conditions.

Users can experiment with the model by:
- Changing the **initial conditions** of the manipulator joints
- Modifying the **desired/reference trajectories**
- Tuning the **controller gains** (PD, PI, and PID)

These parameters can be adjusted directly within the Simulink blocks, allowing
users to observe their effect on system response, stability, tracking performance,
and control effort. This flexibility enables deeper understanding of controller
design and system dynamics through simulation-based experimentation.

## Documentation

All design details, simulation results, and performance plots are explained in
detail in the accompanying project report.

## Directory Structure

```text
2-Link-Manipulator-Control/
├── Final_simulink_model.slx            # Complete Simulink model of the system
├── MATLAB Codes/
│   ├── PD.m                            # PD controller implementation
│   ├── PI.m                            # PI controller implementation
│   └── PID.m                           # PID controller implementation
├── Plots/
│   ├── Plots_Matlab/
│   │   ├── PD/                          # MATLAB plots for PD controller
│   │   ├── PI/                          # MATLAB plots for PI controller
│   │   └── PID/                         # MATLAB plots for PID controller
│   └── Plots_Simulink/
│       ├── PD/                          # Simulink plots for PD controller
│       ├── PI/                          # Simulink plots for PI controller
│       └── PID/                         # Simulink plots for PID controller
├── Problem Statement.pdf               # Project problem statement
├── Report.pdf                          # Detailed project report
└── README.md                           # Project documentation (this file)
```

## Team Members

| Name | Roll Number | Email |
|------|-------------|-------|
| **Nagamalla Sai Abhinav** | 2024102037 | saiabhinav.nagamalla@students.iiit.ac.in |
| **Abhinav Venkata Kota** | 2024102059 | abhinav.kota@students.iiit.ac.in |
| **Sashwat Balaji** | 2024102002 | sashwat.balaji@students.iiit.ac.in |
| **Anay Rungta** | 2024102050 | anay.rungta@students.iiit.ac.in |
| **Nikhil Venkat Atkuru** | 2024102039 | nikhil.atkuru@students.iiit.ac.in |
| **A Pranav** | 2024102038 | pranav.arvind@students.iiit.ac.in |
