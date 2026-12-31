# Continuous-Time LQ Optimal Reinforcement Learning for a 6-DoF Triple Inverted Pendulum

![MATLAB](https://img.shields.io/badge/MATLAB-Control%20System%20Toolbox-0076A8?logo=mathworks&logoColor=white)
![Simulink](https://img.shields.io/badge/Simulink-Environment%20Simulation-E16737?logo=mathworks&logoColor=white)
![Algorithm](https://img.shields.io/badge/Algorithm-Vaisbord--Milhstein%20(Kleinman)-4B8BBE)
![Course](https://img.shields.io/badge/Rutgers%20ECE-332%3A515-CC0033)

An engineering implementation of **continuous-time Linear-Quadratic (LQ) optimal Reinforcement Learning** using the **Vaisbord–Milhstein (Kleinman) policy iteration algorithm** to stabilize a 6-degree-of-freedom (6-DoF) triple inverted pendulum—a foundational dynamic model for humanoid robot walking and push recovery.

Developed for **Rutgers University ECE 332:515 (Reinforcement Learning for Engineering)**, this repository provides two complete, verified implementations of the same control problem:
- **Part A:** Pure MATLAB implementation using algebraic matrix exponential (`expm`) trajectory evaluation.
- **Part B:** Closed-loop MATLAB + Simulink implementation modeling the agent–environment interaction dynamically.

---

## Table of Contents

1. [Project Motivation](#project-motivation)
2. [Mathematical Formulation](#mathematical-formulation)
3. [Vaisbord–Milhstein (Kleinman) Algorithm](#vaisbordmilhstein-kleinman-algorithm)
4. [Repository Structure](#repository-structure)
5. [Implementation Architecture](#implementation-architecture)
6. [Simulation Results & Analysis](#simulation-results--analysis)
7. [Getting Started](#getting-started)
8. [Troubleshooting & Notes](#troubleshooting--notes)
9. [References](#references)

---

## Project Motivation

Stabilizing a 6-DoF triple inverted pendulum is a classic benchmark for bipedal humanoid locomotion. The plant is inherently unstable and numerically stiff, which makes direct nonlinear solvers for the Continuous-Time Algebraic Riccati Equation (CARE) sensitive to scaling and conditioning.

By applying the **Vaisbord–Milhstein (Kleinman) policy iteration algorithm**, the nonlinear Riccati problem is decomposed into a sequence of linear **Algebraic Lyapunov Equations**. Because this iteration is mathematically equivalent to Newton's method in policy space, it guarantees monotonic, quadratic convergence from above to the exact optimal LQ controller without requiring direct Hamiltonian factorization during learning.

---

## Mathematical Formulation

### Continuous-Time State-Space Model

The 6-DoF triple inverted pendulum is modeled as a linear time-invariant (LTI) system:

$$\dot{x}(t) = A x(t) + B u(t), \qquad y(t) = C x(t) + D u(t), \qquad x(0) = x_0$$

with state vector $x(t) \in \mathbb{R}^6$, control input vector $u(t) \in \mathbb{R}^2$, and full-state feedback ($C = I_6$, $D = \mathbf{0}_{6 \times 2}$):

$$A = \begin{bmatrix} -57.75 & -14.42 & -15.82 & -16.26 & -5.50 & -7.00 \\ -25.30 & -43.00 & -12.70 & -11.00 & -13.60 & -5.00 \\ 178.00 & 88.60 & 55.60 & 57.30 & 30.20 & 25.00 \\ 22.90 & -10.00 & -0.14 & -0.08 & 0.04 & -0.008 \\ -26.00 & 37.50 & -3.60 & 0.15 & -0.13 & 0.033 \\ -0.83 & -8.20 & 9.25 & -0.01 & 0.04 & -0.021 \end{bmatrix}, \qquad B = \begin{bmatrix} 1.559 & -0.8 \\ -4.000 & 3.8 \\ 0.650 & -2.4 \\ 0 & 0 \\ 0 & 0 \\ 0 & 0 \end{bmatrix}$$

$$x_0 = \begin{bmatrix} 1 & 1 & 1 & 1 & 1 & 1 \end{bmatrix}^T$$

### Infinite-Horizon LQ Objective

The goal is to synthesize a stabilizing state-feedback policy $u(t) = -F x(t)$ that minimizes the infinite-horizon quadratic cost functional:

$$J(x_0) = \frac{1}{2} \int_0^\infty \left( x^T(t) R_1 x(t) + u^T(t) R_2 u(t) \right) dt$$

where the state and control penalty matrices are:

$$R_1 = 10 I_6, \qquad R_2 = 5 I_2$$

### Existence Conditions

A unique positive-definite stabilizing solution $P$ to the CARE exists if and only if $(A, B)$ is controllable (or stabilizable) and $(A, R_1^{1/2})$ is observable (or detectable). Both full-rank conditions are verified programmatically prior to policy iteration.

---

## Vaisbord–Milhstein (Kleinman) Algorithm

1. **Initialization:** Compute an initial stabilizing feedback gain $F_0$ via pole placement (`place`) such that all eigenvalues of $(A - B F_0)$ lie strictly in the open left-half plane ($\lambda_{\text{desired}} = [-1, -2, -3, -4, -5, -6]$).
2. **Policy Evaluation:** For iteration $k = 1, 2, \dots, N$, solve the linear Algebraic Lyapunov Equation for $P_k$ using MATLAB's `lyap`:
   $$(A - B F_{k-1})^T P_k + P_k (A - B F_{k-1}) + R_1 + F_{k-1}^T R_2 F_{k-1} = 0$$
3. **Performance Evaluation:** Compute the approximate cost under the current policy:
   $$J_k = \frac{1}{2} x_0^T P_k x_0$$
4. **Policy Improvement:** Update the feedback gain matrix:
   $$F_k = R_2^{-1} B^T P_k$$
5. **Convergence:** Repeat until $J_k$ converges monotonically from above to the optimal cost $J_{\text{opt}}$:
   $$J_1 \ge J_2 \ge \dots \ge J_k \ge \dots \ge J_{\text{opt}}$$

---

## Repository Structure

```text
.
├── Part A/                        # Pure MATLAB implementation (algebraic trajectory solver)
│   ├── project_partA.mlx          # Main execution script for Part A
│   ├── reinforcer_partA.mlx       # Policy iteration loop + expm() trajectory computation
│   ├── environment_data.mlx       # State-space matrices (A, B, C, D) and initial state x0
│   ├── optimal_control.mlx        # Controllability/observability checks + direct LQR baseline
│   ├── system_responses.mlx       # Plotting utility for states (x1–x6) and controls (u1, u2)
│   ├── rewards.mlx                # Convergence curve plotter and performance table output
│   └── partA_results.pdf          # Exported Live Script results for Part A
│
├── Part B/                        # MATLAB + Simulink agent-environment implementation
│   ├── project_partB.mlx          # Main execution script for Part B
│   ├── reinforcer_partB.mlx       # Policy iteration loop calling sim('pendulum_model')
│   ├── pendulum_model.slx         # Simulink continuous-time closed-loop plant diagram
│   ├── environment_data.mlx       # State-space matrices (A, B, C, D) and initial state x0
│   ├── optimal_control.mlx        # Controllability/observability checks + direct LQR baseline
│   ├── system_responses.mlx       # Plotting utility for states (x1–x6) and controls (u1, u2)
│   ├── rewards.mlx                # Convergence curve plotter and performance table output
│   └── partB_results.pdf          # Exported Live Script results for Part B
│
├── Screenshots/                   # Exported state, control, and convergence plots
│   ├── performance_plot.jpeg
│   ├── x1_plot.jpeg
│   ├── x2_plot.jpeg
│   ├── x3_plot.jpeg
│   ├── x4_plot.jpeg
│   ├── x5_plot.jpeg
│   ├── x6_plot.jpeg
│   ├── u1_plot.jpeg
│   └── u2_plot.jpeg
│
└── README.md
```

---

## Implementation Architecture

| Component | Part A (Pure MATLAB) | Part B (MATLAB + Simulink) |
| :--- | :--- | :--- |
| **Main Script** | `project_partA.mlx` | `project_partB.mlx` |
| **Reinforcer Function** | `reinforcer_partA.mlx` | `reinforcer_partB.mlx` |
| **Policy Iteration Engine** | `lyap()` + `inv(R2) * B' * Pi` | `lyap()` + `inv(R2) * B' * Pi` |
| **Environment Simulation** | Algebraic matrix exponential `expm((A - B*F0)*t) * x0` | Dynamic Simulink model (`pendulum_model.slx`) via `sim()` |
| **Time Horizon** | $t \in [0, 10]\text{ s}$ ($\Delta t = 0.05\text{ s}$) | $t \in [0, 10]\text{ s}$ (Simulink solver) |
| **Workspace Interface** | Local MATLAB function variables | `assignin('base', ...)` pushing $A, B, C, D, x_0, F_0$ to Simulink |
| **Exported Output** | `Part A/partA_results.pdf` | `Part B/partB_results.pdf` |

---

## Simulation Results & Analysis

### 1. System Verification
- **Controllability:** $\text{rank}(\mathcal{C}(A, B)) = 6$ (Full rank)
- **Observability:** $\text{rank}(\mathcal{O}(A, R_1)) = 6$ (Full rank)
- **Theoretical Optimal Cost (`lqr`):** $J_{\text{opt}} = 5582.1$

### 2. Performance Convergence
The Vaisbord–Milhstein algorithm demonstrates rapid, monotonic cost reduction across the required 6 iterations, roughly halving the performance index at every early step:

| Iteration ($k$) | Approximate Performance ($J_k$) | Reduction from Previous Step |
| :---: | :---: | :---: |
| **1** | `728,813.41` | — |
| **2** | `357,558.17` | -50.9% |
| **3** | `176,493.22` | -50.6% |
| **4** | `91,783.00` | -48.0% |
| **5** | `51,227.79` | -44.2% |
| **6** | `31,017.55` | -39.5% |

> **Extended Convergence Check:** Running the loop to **15 iterations** confirms quadratic Newton-type convergence, settling directly onto the exact optimal value $J_{\text{opt}} \approx 5582.1$.

<p align="center">
  <img src="Screenshots/performance_plot.jpeg" alt="Performance Convergence" width="650">
</p>

### 3. State Trajectories ($x_1$–$x_6$)
Both the pure algebraic MATLAB solver (`Part A`) and the Simulink closed-loop simulation (`Part B`) produced matching trajectories. All six states stabilize to equilibrium ($x \to 0$) within **4 to 6 seconds**, with $x_5$ and $x_6$ exhibiting the largest initial transient overshoots (peaking near $\sim 14$ and $\sim 55$, respectively).

| State $x_1$ | State $x_2$ |
| :---: | :---: |
| ![State x1](Screenshots/x1_plot.jpeg) | ![State x2](Screenshots/x2_plot.jpeg) |

| State $x_3$ | State $x_4$ |
| :---: | :---: |
| ![State x3](Screenshots/x3_plot.jpeg) | ![State x4](Screenshots/x4_plot.jpeg) |

| State $x_5$ | State $x_6$ |
| :---: | :---: |
| ![State x5](Screenshots/x5_plot.jpeg) | ![State x6](Screenshots/x6_plot.jpeg) |

### 4. Control Actions ($u_1, u_2$)
Due to the high stiffness of the triple inverted pendulum, both inputs apply an aggressive initial corrective effort at $t = 0$ before settling smoothly to zero. Restricting the y-axis to `[-100, 100]` cleanly resolves the transient recovery and steady-state behavior.

| Control Input $u_1$ | Control Input $u_2$ |
| :---: | :---: |
| ![Control u1](Screenshots/u1_plot.jpeg) | ![Control u2](Screenshots/u2_plot.jpeg) |

---

## References

1. L. Xu and Z. Gajic, *Reinforcements Learning for Engineering Design Projects*. MathWorks (in preparation), 2026.
2. Z. Gajic, "Linear-Quadratic Optimal Reinforcement Learning Controller Design in Continuous-Time for a Triple Inverted Pendulum (Humanoid Robot Walking)," Course 332:515 Project Instructions, Rutgers University, New Brunswick, NJ, Fall 2026.
