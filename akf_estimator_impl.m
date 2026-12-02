function [SOC_est, Vrc1_est, Vrc2_est, I_bias_est, P, Q, R_adaptive] = akf_estimator_impl(I_meas, V_meas, dt, P, Q, R)
    % --- FIRST-PRINCIPLES AUGMENTED STATE ADAPTIVE KALMAN FILTER (AKF) ---
    
    % Model Physical Parameters
    Qmax = 18000;
    eta = 1.0;
    R0 = 0.025;
    R1 = 0.015; C1 = 2000;
    R2 = 0.030; C2 = 10000;
    
    % OCV Coefficients
    K0 = 3.434; K1 = 0.697; K2 = -0.015; K3 = 0.098; K4 = -0.052;
    
    % Adaptive Filter Settings
    M = 30; % Sliding window size (3 seconds at dt=0.1)
    
    % Persistent variables
    persistent x_est initialized innovation_history hist_idx
    
    if isempty(initialized) || isempty(x_est)
        % Initial states [SOC, Vrc1, Vrc2, Ibias] (Incorrect initial SOC)
        x_est = [0.60; 0.0; 0.0; 0.0]; 
        
        % Innovation history buffer for sliding window
        innovation_history = zeros(M, 1);
        hist_idx = 1;
        
        initialized = true;
    end
    
    %% 1. PREDICTION STEP (Time Update)
    I_pred = I_meas - x_est(4);
    
    x_next = zeros(4,1);
    x_next(1) = x_est(1) - (eta * dt / Qmax) * I_pred;
    x_next(2) = (1 - dt / (R1 * C1)) * x_est(2) + (dt / C1) * I_pred;
    x_next(3) = (1 - dt / (R2 * C2)) * x_est(3) + (dt / C2) * I_pred;
    x_next(4) = x_est(4); 
    
    % Safe limits
    x_next(1) = max(1e-4, min(1 - 1e-4, x_next(1)));
    
    % Evaluate State Transition Jacobian (A_k)
    A = [1,  0,  0,  (eta * dt / Qmax);
         0,  1 - dt/(R1*C1),  0,  -dt/C1;
         0,  0,  1 - dt/(R2*C2),  -dt/C2;
         0,  0,  0,  1];
     
    % Predict Covariance
    P_pred = A * P * A' + Q;
    
    %% 2. CORRECTION & ADAPTATION STEP (Measurement Update)
    % Compute predicted OCV using guarded state
    z_safe = max(1e-4, min(1 - 1e-4, x_next(1)));
    V_oc = K0 + K1*z_safe + K2/z_safe + K3*log(z_safe) + K4*log(1 - z_safe);
    
    % Predicted Terminal Voltage
    V_pred = V_oc - x_next(2) - x_next(3) - R0 * I_pred;
    
    % Analytical Derivative of OCV with respect to SOC
    dVoc_dz = K1 - (K2 / (z_safe^2)) + (K3 / z_safe) - (K4 / (1 - z_safe));
    
    % Measurement Matrix Jacobian (C_k)
    C = [dVoc_dz, -1, -1, R0];
    
    % Compute Innovation
    residual = V_meas - V_pred;
    
    % --- UPDATE SLIDING WINDOW & CALCULATE ADAPTIVE NOISE ---
    innovation_history(hist_idx) = residual;
    hist_idx = hist_idx + 1;
    if hist_idx > M
        hist_idx = 1;
    end
    
    % Calculate empirical innovation variance (Ce)
    C_e = var(innovation_history);
    
    % Adapt R online (with numerical safety guards)
    R_new = C_e - C * P_pred * C';
    R = max(1e-5, min(1e-2, R_new)); % Clamped between 1e-5 and 1e-2
    
    % Compute Innovation Covariance S
    S = C * P_pred * C' + R;
    
    % Compute Kalman Gain
    K_gain = P_pred * C' / S;
    
    % Adapt Q online (Sage-Husa formulation for Q scaling)
    Q_new = K_gain * C_e * K_gain';
    
    % Keep Q-matrix components stable while adapting
    % We allow the bias process variance to scale dynamically based on performance
    Q(4,4) = max(1e-8, min(1e-4, Q_new(4,4))); 
    
    % Update State Estimate and Covariance
    x_est = x_next + K_gain * residual;
    P = (eye(4) - K_gain * C) * P_pred;
    
    % Clean outputs
    SOC_est = x_est(1);
    Vrc1_est = x_est(2);
    Vrc2_est = x_est(3);
    I_bias_est = x_est(4);
    R_adaptive = R;
end