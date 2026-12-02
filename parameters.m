% Battery Capacity and Efficiency
Qmax = 18000;  % 5 Ah capacity converted to Ampere-seconds (5 * 3600)
eta  = 1.0;    % Coulombic efficiency

% 2RC Network Parameters
R0 = 0.025;    % Ohmic internal resistance (Ohms)
R1 = 0.015;    % Short-term transient resistance (Ohms)
C1 = 2000;     % Short-term capacitance (Farads) -> tau1 = 30 seconds
R2 = 0.030;    % Long-term diffusion resistance (Ohms)
C2 = 10000;    % Long-term capacitance (Farads) -> tau2 = 300 seconds

% OCV Parameters
K0 = 3.434; K1 = 0.697; K2 = -0.015; K3 = 0.098; K4 = -0.052;

z_init = 0.8;
dt = 0.1;
t_end = 4000;

% tunable, ekf gains
Q_gains = [1e-8, 1e-7, 1e-10, 1e-6];
R_gain = 0.0001;

% ukf gains
% Covariance Initialization
P_ukf = diag([1e-2, 1e-4, 1e-4, 1e-3]); 
Q_ukf = diag([1e-8, 1e-7, 1e-10, 1e-6]); 
% Measurement Noise R
R_ukf = 0.0001;

% akf gains
% Initialize baseline Process Noise Q
Q_akf = diag([1e-8, 1e-7, 1e-10, 1e-6]);
% Covariance Initialization
P_akf = diag([1e-2, 1e-4, 1e-4, 1e-3]);
% Initialize baseline Measurement Noise R
R_akf = 0.0001; 

%Modeling SOH and Hysterisis
gamma = 5;
M0 = 0.02; % maximum hysteresis voltage scaling factor
M = 0;

% this is a low fidelity model of soh degration as i dont have a thermal model yet
a = 0.008165 ; % calculated using Ah-Throughput Model (Cycle-Based) for a 5 Ah battery 
alpha = 1/2;

% zeta = 5; % R doubles at %80 soh % planned to use for soh-R linear change but never mind









