# Battery-SOC-Estimation-Simulink

# 🔋 First-Principles Battery State Estimation Suite (EKF, UKF & Adaptive KF)

A **MATLAB/Simulink** implementation and benchmark of non-linear state estimators for **Electric Vehicle (EV) Battery Management Systems (BMS)**. This project develops an **Extended Kalman Filter (EKF)**, **Unscented Kalman Filter (UKF)**, and **Sage-Husa Adaptive Kalman Filter (AKF)** from first principles without using built-in filtering toolboxes.

## 🚀 Key Highlights
* **Zero Built-In Toolboxes:** Analytical Jacobians, sigma-point transforms, and adaptive covariance updates coded from scratch (`dt = 0.1s`).
* **State-Augmented Estimation:** Simultaneously estimates `[SOC, V_rc1, V_rc2, I_bias]` to track battery charge and compensate for an **80 mA current sensor bias**.
* **High-Fidelity 2RC Plant (`battery.slx`):** Models a 5 Ah NMC cell with guarded OCV-SOC curves, voltage hysteresis, SOH capacity degradation, and sensor white noise.
* **Fast Convergence & Accuracy:** Recovers from a **20% initial SOC offset** (60% initial guess vs. 80% true SOC) and maintains **<1% steady-state error** over a 4,000s dynamic EV drive cycle.

## 📂 Project Files
* `parameters.m` – Battery physical parameters, 2RC constants, and initial filter covariances.
* `drive_cycle.m` – Dynamic EV pulse-discharge/charging profile (`I_profile`) and sensor noise/bias setup.
* `battery.slx` – Simulink hybrid model containing the continuous 2RC plant and discrete EKF/UKF/AKF blocks.
* `ekf_estimator_impl.m` / `ukf_estimator_impl.m` / `akf_estimator_impl.m` – First-principles estimator functions.
* `test.m` – Automated simulation runner, RMSE/MAE benchmark table, and comparison plotter.

## 🛠️ How to Run
1. Run `parameters.m` to load physical battery parameters into the MATLAB Workspace.
2. Run the Phase 2 drive cycle script (`drive_cycle.m`) to generate `I_profile` and sensor noise/bias.
3. Run `test.m` to execute `battery.slx`, print RMSE/MAE metrics, and generate all comparison plots.

## 📊 Simulation Results

### 1. True vs. Estimated SOC Trajectory
![True vs Estimated SOC](soc_tracking.png)

### 2. SOC Estimation Absolute Error Comparison
![SOC Error Comparison](error_comparison.png)

### 3. Individual Estimator Performance Breakdown
![Separate Estimator Errors](separate_error.png)

