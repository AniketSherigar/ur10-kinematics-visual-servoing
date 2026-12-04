# Industrial Robotics: Kinematics, Model-Based Control & Visual Servoing

![MATLAB](https://img.shields.io/badge/MATLAB-Robotics%20System%20Toolbox-orange) ![UR10](https://img.shields.io/badge/Robot-UR10%206--DOF-blue) ![Reis RV6](https://img.shields.io/badge/Control-Model--Based%20%7C%20PI%20%7C%20ReDuS-green) ![Vision](https://img.shields.io/badge/Vision-Igus%20ReBeL%20%7C%20OpenCV-red)

> Three industrial robotics hardware and simulation labs completed at **Hochschule Darmstadt** covering **6-DOF Denavit-Hartenberg forward kinematics & numerical Jacobian inverse kinematics** on a **Universal Robots UR10**, **nonlinear model-based, cascaded P-PI, and ReDuS joint control** on a **Reis RV6 single-axis test bench**, and **monocular image-based visual servoing (Dynamic Look-and-Move)** on an **Igus ReBeL 6-DOF** arm.

## Lab Overview

| Lab | Robot / Hardware | Core Methods & Deliverables |
| :--- | :--- | :--- |
| **Lab 1** (`lab01_ur10_kinematics/`) | Universal Robots UR10 (6-DOF) | Symbolic DH forward kinematics ($T_6^0$), recursive link velocities & $6\times 6$ Jacobian $J_0(q)$, PTP (`MoveJ`) vs. Jacobian-inverse LIN (`MoveL`) trajectory simulation, and singularity/manipulability analysis |
| **Lab 2** (`lab02_single_joint_control/`) | Reis RV6 Joint 3 Test Bench (Adwin Goldbox, Harmonic Drive $u=160$) | Nonlinear inverse-dynamics compensation ($M^*, b^*$), pure model-based $PT_2$ control, cascaded P-PI and P-ReDuS velocity/position control, and model-mismatch robustness tests across 9 experiments |
| **Lab 3** (`lab03_visual_servoing/`) | Igus ReBeL 6-DOF + Raspberry Pi 4B HQ Camera (OpenCV) | 6-DOF DH kinematics with 60 mm ball TCP, pinhole camera & image Jacobian $J_v$, intrinsic/extrinsic hand-eye calibration ($T_0^{\text{cam}}$), and closed-loop Dynamic Look-and-Move visual servoing |

---

## Experimental Results

### Lab 1: UR10 Forward & Inverse Kinematics
* **Symbolic DH Model (`UART10prep.m`):** Derived individual transformations $T_1^0 \dots T_6^5$ (with $180^\circ$ base-frame Z-rotation correction) and verified $T_6^0$ against the reference pose at $q_{\text{test}} = [10^\circ, 20^\circ, 30^\circ, 40^\circ, 50^\circ, 60^\circ]^T$ with exact numerical agreement.
* **PTP Joint-Space Validation (`MoveJ`, $q_A \to q_B \to q_C \to q_D \to q_E \to q_A$):**
  * Symbolic DH paths overlapped closely with the MATLAB Robotics System Toolbox simulation, tracing curved Cartesian arcs as expected for joint-space interpolation.
  * Physical UR10 TCP positions matched MATLAB predictions within **6.74 mm – 13.66 mm** for $q_B$–$q_E$ (with Z-axis errors within $\pm 3\text{ mm}$ across all poses) and **30.27 mm** at maximum horizontal reach ($q_A$, $x \approx 1225\text{ mm}$) due to TCP/base calibration offsets and link compliance.
* **Linear Cartesian Motion & Singularity Analysis (`MoveL`, $q_A \to p_U \to p_V \to p_W \to p_A$):**
  * Completed iterative numerical inverse kinematics ($\Delta q = J_0(q)^{-1}\Delta x$) with constant orientation; increasing interpolation steps ($N = 10 \to 50 \to 100$) progressively eliminated linearization curvature.
  * After completing the 200-step closed loop ($N=50$/segment), joint angles returned to $q_A$ within a maximum drift of **$9.46^\circ$** on Joint 4 due to cumulative linearization error.
  * $\det(J_0)$ stayed strictly negative and non-zero ($-0.30$ to $-0.01$) across all 200 steps—confirming a singularity-free path—while a low-manipulability zone near steps 65–75 ($\det(J_0) \approx -0.01$) directly correlated with joint velocity spikes up to **$+8.5^\circ/\text{step}$** ($q_1$) and **$+8.0^\circ/\text{step}$** ($q_4$).

![UR10 Linear Cartesian Motion Simulation](media/lab1_ur10_ptp_lin.png)
![UR10 Jacobian Determinant along LIN Path](media/lab1_ur10_det_jacobian.png)
![UR10 Joint Velocities along LIN Path](media/lab1_ur10_joint_vel.png)

---

### Lab 2: Model-Based Control of a Single Joint Axis (Reis RV6)
* **Nonlinear Plant & Inverse Model:** Identified motor-to-joint dynamics ($u = 160$, $K_M = 0.2596\text{ Nm/V}$) yielding inverse-model parameters $M^* = 0.3377$ and $b^*(q,\dot{q}) = 0.9245\dot{q} + 0.8881\cos(q)$ to linearize gravity and viscous friction into a virtual double-integrator plant.
* **Controller Design & 9 Hardware Experiments (`Exp1`–`Exp9`, Ramp $v_m = 1.5\text{ rad/s}, b_m = 1\text{ rad/s}^2, s_e = 10\text{ rad}$):**
  * **Pure Model-Based $PT_2$ (Exp 1–3, $a_0 = 156.25, a_1 = 25$):** Sensitive to unmodeled load changes; mounting 3 asymmetric steel plates without updating $m$ introduced significant steady-state position error, which decreased once mass $m$ was updated in the HMI.
  * **Cascaded P-PI Control (Exp 4–6, $K_P = 22.5, T_N = 0.144\text{ s}, K_I = 156.25, K_L = 9$):** Inner velocity loop achieved $0.061\text{ s}$ rise time and 15.5% overshoot; the integral term eliminated steady-state error even under intentional model mismatches ($+5\text{ kg}$ and $m = 0$).
  * **Cascaded P-ReDuS Control (Exp 7–9, $d_{Rv} = 0.7, T_{Rv} = 0.04\text{ s}$):** Replaced the inner PI loop with a ReDuS velocity controller to enforce exact $PT_2$ velocity dynamics and benchmark robustness under exact, $+5\text{ kg}$, and $m=0$ mass parameters.

![Single-Joint Cascaded Control Experiment](media/lab2_single_joint_exp.png)

---

### Lab 3: Image-Based Visual Servoing (Igus ReBeL 6-DOF)
* **Forward Kinematics & Redundancy (`Lab3Prep.m`):** Built the 6-DOF DH model including the 60 mm centric ball tool ($d_6 = 186\text{ mm}$). Evaluating 5 distinct joint configurations converged to the identical TCP position **$(250, 10, 400)\text{ mm}$** with different ZYX Euler orientations, demonstrating multiple inverse-kinematics solutions for pure positioning.
* **Camera Model & Hand-Eye Calibration:**
  * Downsampled the 12 MP Raspberry Pi HQ camera ($4056\times 3040$, $d_{px} = 1.55\text{ }\mu\text{m}$) to **$640\times 480$** ($d_{px,\text{red}} = 9.823\text{ }\mu\text{m}$) with ROI template matching to achieve 15–20 fps real-time tracking.
  * Measured three calibration poses ($P_A, P_B, P_C$) to determine workspace scale **$r = 0.827\text{ mm/px}$** ($150\text{ mm} \leftrightarrow 181.22\text{ px}$), working distance **$c_z = 500\text{ mm}$** ($l = 6\text{ mm}$), camera Z-rotation **$-47.84^\circ$**, and camera origin in base coordinates **$p_{0,\text{cam}}^{(0)} = [258.39, -46.04, 897.5]^T\text{ mm}$**.
* **Closed-Loop Dynamic Look-and-Move ($K_P = 1$, $T_{\text{IPO}} = 10\text{ ms}$ via CAN):** Consistently drove the TCP ball to zero pixel error at the taught destination template in image space, even with coarse monocular calibration and fixed depth assumption $c_z$.

![Igus ReBeL Camera Calibration Vectors](media/lab3_visual_servoing_frames.png)

---

## Key Learnings

* **Manipulability & Singularity Monitoring:** A non-zero Jacobian determinant does not guarantee smooth motion—monitoring $\det(J_0)$ along Cartesian paths reveals low-manipulability regions early, explaining why joint velocities spike even before reaching a true singularity.
* **Inverse Dynamics vs. Cascaded Feedback:** Pure model-based control ($M^*, b^*$) cancels nonlinear gravity and friction cleanly only when the physical parameters are exact. Combining model-based compensation with an inner integral velocity loop (P-PI or P-ReDuS) provides robust disturbance and payload-mismatch rejection.
* **Why Image-Based Visual Servoing Tolerates Calibration Error:** Closing the loop directly on image-space pixel error ($\Delta f \to 0$) with an inner PI velocity controller means an outer proportional gain ($K_P = 1$) reaches zero steady-state error without requiring exact camera intrinsic/extrinsic calibration.

---

## Repository Structure

```text
├── lab01_ur10_kinematics/        # UR10 symbolic DH, Jacobian IK & PTP/LIN MATLAB scripts
├── lab02_single_joint_control/   # Reis RV6 single-joint Experiments 1–9 data & MATLAB plot scripts
├── lab03_visual_servoing/        # Igus ReBeL 6-DOF DH & image Jacobian MATLAB script
├── media/                        # Trajectory plots, Jacobian analysis & camera calibration visuals
├── .gitignore
├── LICENSE
└── README.md
```

---

## Prerequisites & How to Run
* **Software:** MATLAB **R2024a** or newer (Symbolic Math Toolbox, Robotics System Toolbox).
* **Lab 1:** Run `UART10prep.m` to generate `matlab.mat` (symbolic `T06` and `J`), then run the lab script to simulate PTP (`MoveJ`) and LIN (`MoveL`) trajectories.
* **Lab 2:** Open any `Exp1`–`Exp9` folder in MATLAB and execute its `plot_*.m` scripts to reproduce the recorded hardware trajectories.
* **Lab 3:** Run `Lab3Prep.m` to compute the Igus ReBeL symbolic forward kinematics, 5-testcase TCP poses, and symbolic image Jacobian $J_v$.

```bash
git clone [https://github.com/](https://github.com/)AniketSherigar/ur10-kinematics-visual-servoing.git
```
