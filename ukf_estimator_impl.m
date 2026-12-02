function [SOC_est, Vrc1_est, Vrc2_est, I_bias_est, P] = ukf_estimator_impl(I_meas, V_meas, dt, P, Q, R)
    % --- FIRST-PRINCIPLES AUGMENTED STATE UKF FOR BMS ---
    
    % Model Physical Parameters
    Qmax = 18000;
    eta = 1.0;
    R0 = 0.025;
    R1 = 0.015; C1 = 2000;
    R2 = 0.030; C2 = 10000;
    
    % OCV Coefficients
    K0 = 3.434; K1 = 0.697; K2 = -0.015; K3 = 0.098; K4 = -0.052;
    
    % Dimensions and Scaling
    N = 4; % Number of augmented states
    alpha = 1e-2;
    beta = 2;
    kappa = 0; % K
        
    lambda = alpha^2 * (N + kappa) - N;
    
    % Persistent EKF state structures
    persistent x_est initialized Wm Wc
    
    if isempty(initialized) || isempty(x_est)
        % Initial states [SOC, Vrc1, Vrc2, Ibias] (Deliberately wrong SOC)
        x_est = [0.60; 0.0; 0.0; 0.0]; 
        
        
        % Calculate UKF Weights
        Wm = zeros(2*N+1, 1);
        Wc = zeros(2*N+1, 1);
        
        Wm(1) = lambda / (N + lambda);
        Wc(1) = Wm(1) + (1 - alpha^2 + beta);
        
        for i = 2:(2*N+1)
            Wm(i) = 1 / (2 * (N + lambda));
            Wc(i) = Wm(i);
        end
        
        initialized = true;
    end
    
    %% 1. GENERATE SIGMA POINTS
    % Safe symmetric square root of covariance (using Cholesky)
    % Add a tiny dampening factor to ensure positive definiteness
    P_safe = (P + P') * 0.5 + eye(N) * 1e-12;
    L = chol(P_safe, 'lower');
    
    sigma_points = zeros(N, 2*N+1);
    sigma_points(:, 1) = x_est;
    gamma = sqrt(N + lambda);
    
    for i = 1:N
        sigma_points(:, i+1)   = x_est + gamma * L(:, i);
        sigma_points(:, i+1+N) = x_est - gamma * L(:, i);
    end
    
    %% 2. TIME UPDATE (State & Covariance Prediction)
    sigma_propagated = zeros(N, 2*N+1);
    
    for i = 1:(2*N+1)
        % Extract states for this sigma point
        z_sig     = sigma_points(1, i);
        Vrc1_sig  = sigma_points(2, i);
        Vrc2_sig  = sigma_points(3, i);
        Ibias_sig = sigma_points(4, i);
        
        % Propagated current
        I_pred = I_meas - Ibias_sig;
        
        % Euler dynamic propagation
        sigma_propagated(1, i) = z_sig - (eta * dt / Qmax) * I_pred;
        sigma_propagated(2, i) = (1 - dt / (R1 * C1)) * Vrc1_sig + (dt / C1) * I_pred;
        sigma_propagated(3, i) = (1 - dt / (R2 * C2)) * Vrc2_sig + (dt / C2) * I_pred;
        sigma_propagated(4, i) = Ibias_sig; % Bias random walk
        
        % Keep SOC in safe bounds
        sigma_propagated(1, i) = max(1e-4, min(1 - 1e-4, sigma_propagated(1, i)));
    end
    
    % Compute predicted state mean
    x_pred = zeros(N, 1);
    for i = 1:(2*N+1)
        x_pred = x_pred + Wm(i) * sigma_propagated(:, i);
    end
    
    % Compute predicted covariance
    P_pred = Q;
    for i = 1:(2*N+1)
        dx = sigma_propagated(:, i) - x_pred;
        P_pred = P_pred + Wc(i) * (dx * dx');
    end
    
    %% 3. MEASUREMENT UPDATE (Correction)
    % Re-generate/update Sigma points from predicted state for the measurement mapping
    P_pred_safe = (P_pred + P_pred') * 0.5 + eye(N) * 1e-12;
    L_pred = chol(P_pred_safe, 'lower');
    
    sigma_pred_pts = zeros(N, 2*N+1);
    sigma_pred_pts(:, 1) = x_pred;
    for i = 1:N
        sigma_pred_pts(:, i+1)   = x_pred + gamma * L_pred(:, i);
        sigma_pred_pts(:, i+1+N) = x_pred - gamma * L_pred(:, i);
    end
    
    % Propagate sigma points through non-linear measurement function
    y_sig = zeros(1, 2*N+1);
    for i = 1:(2*N+1)
        z_sig     = sigma_pred_pts(1, i);
        Vrc1_sig  = sigma_pred_pts(2, i);
        Vrc2_sig  = sigma_pred_pts(3, i);
        Ibias_sig = sigma_pred_pts(4, i);
        
        I_pred = I_meas - Ibias_sig;
        
        % Non-linear OCV mapping
        z_safe = max(1e-4, min(1 - 1e-4, z_sig));
        V_oc = K0 + K1*z_safe + K2/z_safe + K3*log(z_safe) + K4*log(1 - z_safe);
        
        y_sig(i) = V_oc - Vrc1_sig - Vrc2_sig - R0 * I_pred;
    end
    
    % Compute predicted output mean
    y_pred = 0;
    for i = 1:(2*N+1)
        y_pred = y_pred + Wm(i) * y_sig(i);
    end
    
    % Compute measurement innovation covariance S and cross-covariance Pxy
    S = R;
    Pxy = zeros(N, 1);
    for i = 1:(2*N+1)
        dy = y_sig(i) - y_pred;
        dx = sigma_pred_pts(:, i) - x_pred;
        
        S = S + Wc(i) * (dy * dy);
        Pxy = Pxy + Wc(i) * (dx * dy);
    end
    
    % Compute Kalman Gain
    K_gain = Pxy / S;
    
    % Correct state and covariance
    x_est = x_pred + K_gain * (V_meas - y_pred);
    P = P_pred - K_gain * S * K_gain';
    
    % Output assignments
    SOC_est = x_est(1);
    Vrc1_est = x_est(2);
    Vrc2_est = x_est(3);
    I_bias_est = x_est(4);
end