%% DC Motor Speed Control Simulation for EV Application
% =========================================================
% Project: Electric Vehicle Motor Speed Control
% Relevance: GET - Electrical/Electronic Role
% Topics Covered:
%   - DC Motor modeling (electrical machines)
%   - PID Control (control systems)
%   - Power electronics interface (PWM duty cycle)
%   - Data logging and analysis
% =========================================================

clc; clear; close all;

%% ---- 1. MOTOR PARAMETERS (Typical EV DC Motor) ----
R  = 0.5;       % Armature resistance (Ohms)
L  = 0.01;      % Armature inductance (Henry)
Kb = 0.05;      % Back-EMF constant (V·s/rad)
Kt = 0.05;      % Torque constant (N·m/A)
J  = 0.02;      % Rotor inertia (kg·m²)
B  = 0.001;     % Viscous friction (N·m·s/rad)
TL = 1.0;       % Load torque (N·m)  — simulates road resistance

%% ---- 2. SIMULATION SETTINGS ----
dt      = 0.001;        % Time step (s)
t_end   = 5.0;          % Total simulation time (s)
t       = 0:dt:t_end;   % Time vector
n       = length(t);

%% ---- 3. REFERENCE SPEED PROFILE (like EV drive cycle) ----
% Speed ramps up, holds, then changes — like real driving
omega_ref = zeros(1, n);
for i = 1:n
    if t(i) < 1.0
        omega_ref(i) = 100 * t(i);      % Ramp up: 0 → 100 rad/s in 1s
    elseif t(i) < 3.0
        omega_ref(i) = 100;              % Hold at 100 rad/s
    elseif t(i) < 4.0
        omega_ref(i) = 100 - 50*(t(i)-3.0); % Ramp down to 50 rad/s
    else
        omega_ref(i) = 50;               % Hold at 50 rad/s
    end
end

%% ---- 4. PID CONTROLLER GAINS ----
Kp = 10.0;   % Proportional gain
Ki = 5.0;    % Integral gain
Kd = 0.5;    % Derivative gain

%% ---- 5. INITIALIZE STATE VARIABLES ----
omega   = zeros(1, n);   % Motor speed (rad/s)
ia      = zeros(1, n);   % Armature current (A)
Va      = zeros(1, n);   % Applied voltage (V)
Va_max  = 48;            % Battery voltage limit (V) — e.g. 48V EV system

% PID internals
integral_err = 0;
prev_err     = 0;

%% ---- 6. SIMULATION LOOP (Euler Integration) ----
fprintf('Running EV Motor Simulation...\n');

for i = 1:n-1
    % --- PID Error ---
    err        = omega_ref(i) - omega(i);
    integral_err = integral_err + err * dt;
    derivative   = (err - prev_err) / dt;
    prev_err     = err;

    % --- PID Output = Voltage Command ---
    Va(i) = Kp*err + Ki*integral_err + Kd*derivative;

    % --- Voltage Saturation (PWM duty cycle limit) ---
    Va(i) = max(0, min(Va_max, Va(i)));

    % --- Motor Electrical Equation: L*dia/dt = Va - R*ia - Kb*omega ---
    dia = (Va(i) - R*ia(i) - Kb*omega(i)) / L;
    ia(i+1) = ia(i) + dia * dt;
    ia(i+1) = max(0, ia(i+1));   % Current can't go negative (diode effect)

    % --- Motor Mechanical Equation: J*domega/dt = Kt*ia - B*omega - TL ---
    domega = (Kt*ia(i) - B*omega(i) - TL) / J;
    omega(i+1) = max(0, omega(i) + domega * dt);
end
Va(n) = Va(n-1);

fprintf('Simulation Complete!\n\n');

%% ---- 7. DATA ANALYSIS ----
% Convert rad/s to RPM for readability
rpm     = omega * (60 / (2*pi));
rpm_ref = omega_ref * (60 / (2*pi));

% Steady-state error (last 0.5s window)
ss_idx = t >= 4.5;
ss_error_rpm = mean(rpm_ref(ss_idx)) - mean(rpm(ss_idx));
peak_current  = max(ia);
peak_voltage  = max(Va);

fprintf('===== PERFORMANCE REPORT =====\n');
fprintf('Peak Current drawn   : %.2f A\n', peak_current);
fprintf('Peak Voltage applied : %.2f V\n', peak_voltage);
fprintf('Steady-state error   : %.2f RPM\n', ss_error_rpm);
fprintf('Final speed achieved : %.1f RPM (target: %.1f RPM)\n', ...
        mean(rpm(ss_idx)), mean(rpm_ref(ss_idx)));
fprintf('===============================\n');

%% ---- 8. PLOTTING RESULTS ----
figure('Name','EV DC Motor Speed Control','NumberTitle','off', ...
       'Position',[100 80 1000 700]);

% --- Plot 1: Speed Tracking ---
subplot(3,1,1);
plot(t, rpm_ref, 'r--', 'LineWidth', 1.5, 'DisplayName', 'Reference Speed');
hold on;
plot(t, rpm, 'b-', 'LineWidth', 1.5, 'DisplayName', 'Actual Speed');
xlabel('Time (s)'); ylabel('Speed (RPM)');
title('Motor Speed Tracking — PID Control');
legend('Location','best'); grid on;
ylim([-50 1200]);

% --- Plot 2: Armature Current ---
subplot(3,1,2);
plot(t, ia, 'g-', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('Current (A)');
title('Armature Current (reflects motor load — like EV traction demand)');
grid on;

% --- Plot 3: Applied Voltage (PWM equivalent) ---
subplot(3,1,3);
plot(t, Va, 'm-', 'LineWidth', 1.5);
yline(Va_max, 'k--', 'Battery Limit', 'LabelHorizontalAlignment','left');
xlabel('Time (s)'); ylabel('Voltage (V)');
title('Applied Voltage — Simulates PWM Inverter Output');
grid on;

sgtitle('EV Motor Control Simulation | GET Electrical Project', 'FontSize', 13, 'FontWeight', 'bold');

%% ---- 9. SAVE DATA (like real ECU data logging) ----
log_data = table(t', omega_ref', omega', ia', Va', ...
    'VariableNames', {'Time_s','RefSpeed_rads','ActSpeed_rads','Current_A','Voltage_V'});
writetable(log_data, 'motor_log.csv');
fprintf('\nData logged to motor_log.csv\n');
