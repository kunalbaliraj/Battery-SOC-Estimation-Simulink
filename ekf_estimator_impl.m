function [SOC_est, Vrc1_est, Vrc2_est, I_bias_est] = ekf_estimator_impl(I_meas, V_meas, dt, Q_diag, R_val)
    % --- FIRST-PRINCIPLES AUGMENTED STATE EKF FOR BMS ---
    
    % Model Physical Parameters
    Qmax = 18000;
    eta = 1.0;
    R0 = 0.025;
    R1 = 0.015; C1 = 2000;
    R2 = 0.030; C2 = 10000;
    
    % OCV Coefficients
    K0 = 3.434; K1 = 0.697; K2 = -0.015; K3 = 0.098; K4 = -0.052;
    
    % State and covariance must remain persistent across time steps
    persistent x_est P initialized
    
    if isempty(initialized)
        % State Initial guesses: [SOC, Vrc1, Vrc2, Ibias]
        x_est = [0.60; 0.0; 0.0; 0.0]; 
        
        % Error Covariance Initialization
        P = diag([1e-2, 1e-4, 1e-4, 1e-3]);
        
        initialized = true;
    end
    
    % Dynamically map inputs to noise matrices on every function call
    Q = diag(Q_diag); % Expects a 4x1 or 1x4 vector, e.g., [1e-8, 1e-7, 1e-7, 1e-9]
    R = R_val;        % Expects a scalar variance, e.g., 0.0001
    
    %% 1. PREDICTION STEP (Time Update)
    I_pred = I_meas - x_est(4);
    
    x_next = zeros(4,1);
    x_next(1) = x_est(1) - (eta * dt / Qmax) * I_pred;
    x_next(2) = (1 - dt / (R1 * C1)) * x_est(2) + (dt / C1) * I_pred;
    x_next(3) = (1 - dt / (R2 * C2)) * x_est(3) + (dt / C2) * I_pred;
    x_next(4) = x_est(4); 
    
    x_next(1) = max(1e-4, min(1 - 1e-4, x_next(1)));
    
    A = [1,  0,  0,  (eta * dt / Qmax);
         0,  1 - dt/(R1*C1),  0,  -dt/C1;
         0,  0,  1 - dt/(R2*C2),  -dt/C2;
         0,  0,  0,  1];
     
    P_pred = A * P * A' + Q;
    
    %% 2. CORRECTION STEP (Measurement Update)
    z_safe = max(1e-4, min(1 - 1e-4, x_next(1)));
    V_oc = K0 + K1*z_safe + K2/z_safe + K3*log(z_safe) + K4*log(1 - z_safe);
    
    V_pred = V_oc - x_next(2) - x_next(3) - R0 * I_pred;
    
    dVoc_dz = K1 - (K2 / (z_safe^2)) + (K3 / z_safe) - (K4 / (1 - z_safe));
    
    C = [dVoc_dz, -1, -1, R0];
    
    residual = V_meas - V_pred;
    S = C * P_pred * C' + R;
    K_gain = P_pred * C' / S;
    
    x_est = x_next + K_gain * residual;
    P = (eye(4) - K_gain * C) * P_pred;
    
    SOC_est = x_est(1);
    Vrc1_est = x_est(2);
    Vrc2_est = x_est(3);
    I_bias_est = x_est(4);
end