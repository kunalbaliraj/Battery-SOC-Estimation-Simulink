%% --- PHASE 6: BMS ESTIMATION BENCHMARK SUITE ---
simOut = sim('battery');

logs = simOut.logsout;

%% --- PHASE 5: EXTRACT LOGGED SIGNALS ---
% This section extracts the signals directly from the Simulink logsout object.
% (Assumes your simulation output is saved as 'out' or 'simOut')

% Extract the State of Charge (SOC) signals
z_true = logs.get('z').Values;              % True State of Charge
z_ekf  = logs.get('SOC_est').Values;        % EKF Estimated SOC
z_ukf  = logs.get('SOC_est_ukf').Values;    % UKF Estimated SOC
z_akf  = logs.get('SOC_est_akf').Values;    % AKF Estimated SOC

% Extract physical battery measurements and states
V_meas = logs.get('V_meas').Values;         % Measured terminal voltage
V_oc   = logs.get('V_oc').Values;           % Open Circuit Voltage
V_t    = logs.get('V_t').Values;            % True terminal voltage (or model V_t)
I_meas = logs.get('I_meas').Values;         % Measured current


%% --- PHASE 6: BMS ESTIMATION BENCHMARK SUITE ---

% Extract signals from timeseries objects (handling variable step alignment)
t_common = z_true.Time;
soc_true = z_true.Data;

% Resample estimates to match the exact time vector of the true plant
soc_ekf  = resample(z_ekf, t_common).Data;
soc_ukf  = resample(z_ukf, t_common).Data;
soc_akf  = resample(z_akf, t_common).Data;

% Cut out the initial convergence phase (e.g., first 200 seconds) 
% to evaluate steady-state tracking accuracy fairly
eval_idx = t_common > 200;
t_eval   = t_common(eval_idx);
s_true   = soc_true(eval_idx);
s_ekf    = soc_ekf(eval_idx);
s_ukf    = soc_ukf(eval_idx);
s_akf    = soc_akf(eval_idx);

% 1. Compute Root Mean Squared Error (RMSE) from first principles
rmse_ekf = sqrt(mean((s_true - s_ekf).^2));
rmse_ukf = sqrt(mean((s_true - s_ukf).^2));
rmse_akf = sqrt(mean((s_true - s_akf).^2));

% 2. Compute Maximum Absolute Error (MAE)
mae_ekf  = max(abs(s_true - s_ekf));
mae_ukf  = max(abs(s_true - s_ukf));
mae_akf  = max(abs(s_true - s_akf));

% Print Research Summary Table to Command Window
fprintf('\n========================================================\n');
fprintf('           BMS STATE ESTIMATION PERFORMANCE RECON      \n');
fprintf('========================================================\n');
fprintf('Algorithm   |   RMSE (SOC)   |   Max Absolute Error (MAE) \n');
fprintf('--------------------------------------------------------\n');
fprintf('EKF         |   %8.5f     |   %8.5f\n', rmse_ekf, mae_ekf);
fprintf('UKF         |   %8.5f     |   %8.5f\n', rmse_ukf, mae_ukf);
fprintf('AKF         |   %8.5f     |   %8.5f\n', rmse_akf, mae_akf);
fprintf('========================================================\n');

% Plot Absolute Error Comparison Curves
figure('Color', [1 1 1]);
plot(t_eval, abs(s_true - s_ekf) * 100, '--', 'LineWidth', 1.1, 'Color', [0.85 0.33 0.1]); hold on;
plot(t_eval, abs(s_true - s_ukf) * 100, '-', 'LineWidth', 0.8, 'Color', [0.49 0.18 0.56]);
plot(t_eval, abs(s_true - s_akf) * 100, '-', 'LineWidth', 1.0, 'Color', [0.47 0.67 0.19]);

grid on;
xlabel('Time (seconds)', 'FontSize', 11);
ylabel('Absolute Error (%)', 'FontSize', 11);
title('SOC Estimation Absolute Error Comparison', 'FontSize', 12);
legend('Static EKF', 'Static UKF', 'Adaptive KF (Sage-Husa)', 'Location', 'Best');
figure('Color', [1 1 1]);
subplot(3,1,1); plot(t_eval, abs(s_true - s_ekf)*100, 'Color', [0.85 0.33 0.1]); grid on; ylabel('EKF Error (%)'); title('SOC Estimation Absolute Error Comparison');
subplot(3,1,2); plot(t_eval, abs(s_true - s_ukf)*100, 'Color', [0.49 0.18 0.56]); grid on; ylabel('UKF Error (%)');
subplot(3,1,3); plot(t_eval, abs(s_true - s_akf)*100, 'Color', [0.47 0.67 0.19]); grid on; ylabel('AKF Error (%)'); xlabel('Time (seconds)');
% --- TRUE VS ESTIMATED SOC CONVERGENCE PLOT (t = 0 to 4000s) ---
figure('Color', [1 1 1]);
plot(t_common, soc_true * 100, 'k-',  'LineWidth', 2.0); hold on;
plot(t_common, soc_ekf  * 100, '--', 'LineWidth', 1.4, 'Color', [0.85 0.33 0.1]);
plot(t_common, soc_ukf  * 100, ':',  'LineWidth', 1.5, 'Color', [0.49 0.18 0.56]);
plot(t_common, soc_akf  * 100, '-',  'LineWidth', 1.2, 'Color', [0.47 0.67 0.19]);

grid on;
xlabel('Time (seconds)', 'FontSize', 11);
ylabel('State of Charge - SOC (%)', 'FontSize', 11);
title('True vs. Estimated SOC Trajectory & Initial Convergence', 'FontSize', 12);
legend('True Plant SOC ', 'Static EKF ', ...
       'Static UKF ', 'Adaptive KF ', 'Location', 'Best');

