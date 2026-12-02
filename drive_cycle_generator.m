%% --- PHASE 2: DRIVE CYCLE & NOISE GENERATION ---

% 1. Create a Transient Pulse Current Profile
% Time vector from 0 to t_end with a step of dt
time_vec = (0:dt:t_end)';
N = length(time_vec);
I_true_vec = zeros(N, 1);

% Generate repeating pulses (Discharge pulse, rest, charge pulse, rest)
for i = 1:N
    t = time_vec(i);
    cycle_time = mod(t, 400); % Repeat profile every 400 seconds
    
    if cycle_time < 50
        I_true_vec(i) = 15;   % Heavy acceleration / Discharge (15A)
    elseif cycle_time < 150
        I_true_vec(i) = 0;    % Idling / Rest period (0A)
    elseif cycle_time < 180
        I_true_vec(i) = -8;   % Regenerative braking / Charging (-8A)
    else
        I_true_vec(i) = 0;    % Long rest period (0A)
    end
end

% Format for Simulink "From Workspace" block [Time, Data]
I_profile.time = time_vec;
I_profile.signals.values = I_true_vec;
I_profile.signals.dimensions = 1;

% 2. Sensor Noise & Disturbance Specifications
I_bias = 0.08;                % 80mA constant current sensor offset (offset drift)
current_noise_var = 0.01;     % Amperes squared variance
voltage_noise_var = 0.0001;   % Volts squared variance (10mV standard deviation)