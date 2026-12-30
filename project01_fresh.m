%% PROJECT 01 (FRESH): STEP 1 - DEFINING THE MOTOR
clear;      % Erases old variables from Workspace memory
clc;        % Clears old text from Command Window
close all;  % Closes any open graph windows

% --- 1. Physical Motor Constants ---
Ra = 1.2;      % Armature resistance [Ohm]
La = 0.005;    % Armature inductance [Henry]
Kt = 0.08;     % Torque constant [N*m/A]
Ke = 0.08;     % Back-EMF constant [V*s/rad]
J  = 0.002;    % Rotor + load inertia [kg*m^2]
B  = 0.0005;   % Viscous bearing friction [N*m*s/rad]

% --- 2. State-Space Matrices (Packing both equations together) ---
% State vector x = [current; speed]
% Input vector u = [Voltage; Load Torque]
A = [-Ra/La, -Ke/La;
    Kt/J,  -B/J];

B_mat = [1/La,  0;
    0,   -1/J];

% --- 3. Find the motor's natural poles (eigenvalues) ---
poles = eig(A);
disp('=== MOTOR NATURAL POLES ===');
disp(poles);







%% STEP 2: OPEN-LOOP TEST (NO CONTROLLER — JUST 24V BATTERY)
% Tell MATLAB that C picks out speed (the 2nd state in x = [current; speed])
C = [0, 1];
D = [0, 0];

% Bundle A, B_mat, C, D into a single MATLAB state-space object
motor_plant = ss(A, B_mat, C, D);

% Create a time axis from 0 to 2 seconds, stepping by 0.1 milliseconds
dt = 0.0001;
t  = 0:dt:2.0;

% Define the two inputs over time:
Va = 24.0 * (t >= 0.1);   % Apply 24V starting at t = 0.1s
TL = 0.5  * (t >= 1.0);   % Clamp 0.5 N*m load starting at t = 1.0s

% Simulate the motor using lsim (Linear Simulation)
% u has two columns: [Voltage, Load Torque]
u = [Va', TL'];
[w_open, ~, x_open] = lsim(motor_plant, u, t);
i_open = x_open(:, 1);    % Pull out current (1st state)

% Plot Speed and Current
figure('Name', 'Step 2: Open-Loop DC Motor Response', 'Color', 'w');

subplot(2,1,1);
plot(t, w_open, 'b', 'LineWidth', 1.5); grid on;
ylabel('Speed [rad/s]');
title('Open-Loop Shaft Speed (24V Battery, Load Hits at t = 1.0 s)');

subplot(2,1,2);
plot(t, i_open, 'r', 'LineWidth', 1.5); grid on;
ylabel('Current [A]'); xlabel('Time [s]');
title('Open-Loop Armature Current');




%% STEP 3: CLOSED-LOOP CONTROL (BASELINE PID VS. OPEN-LOOP)
w_ref = 150.0 * (t >= 0.1);  % Target speed: 150 rad/s starting at t = 0.1s
Vmax  = 24.0;                % Power supply limit [V]

% Manual starting PID gains
Kp = 0.8;
Ki = 12.0;
Kd = 0.005;

% Memory variables (starting from rest at t = 0)
N      = length(t);
x      = [0; 0];             % x(1) = current [A], x(2) = speed [rad/s]
int_e  = 0;                  % Integral memory (adds up past error)
e_prev = 0;                  % Previous error (for derivative calculation)

% Empty arrays to record history so we can plot them
w_pid = zeros(1, N);
i_pid = zeros(1, N);
v_pid = zeros(1, N);

% Simulation loop: march forward 0.1 ms at a time
for k = 1:N
    % 1. Measure current speed (our virtual sensor)
    w_now = x(2);

    % 2. Calculate Error = Target - Actual
    e = w_ref(k) - w_now;

    % 3. Compute P, I, and D terms
    int_e = int_e + e * dt;          % Integral: accumulate error over time
    der_e = (e - e_prev) / dt;       % Derivative: rate of change of error

    % 4. Calculate desired voltage & clamp to the 24V battery limit
    v_cmd = Kp * e + Ki * int_e + Kd * der_e;
    v_cmd = max(min(v_cmd, Vmax), -Vmax);

    % 5. Push voltage and load torque into the motor physics (x_dot = A*x + B*u)
    x_dot = A * x + B_mat * [v_cmd; TL(k)];
    x     = x + x_dot * dt;          % Update state for the next 0.1 ms

    % 6. Save results for plotting
    w_pid(k) = x(2);
    i_pid(k) = x(1);
    v_pid(k) = v_cmd;
    e_prev   = e;
end

% Plot Closed-Loop vs. Reference Target
figure('Name', 'Step 3: Closed-Loop PID DC Motor Response', 'Color', 'w');

subplot(3,1,1);
plot(t, w_ref, 'k--', 'LineWidth', 1.2); hold on;
plot(t, w_pid, 'b', 'LineWidth', 1.5); grid on;
ylabel('Speed [rad/s]');
legend('Target (150 rad/s)', 'Actual PID Speed', 'Location', 'best');
title('Closed-Loop Shaft Speed (Load Hits at t = 1.0 s)');

subplot(3,1,2);
plot(t, v_pid, 'm', 'LineWidth', 1.2); grid on;
yline(Vmax, 'k:'); yline(-Vmax, 'k:');
ylabel('Voltage [V]');
title('Controller Voltage Command (Clamped at \pm24 V)');

subplot(3,1,3);
plot(t, i_pid, 'r', 'LineWidth', 1.2); grid on;
ylabel('Current [A]'); xlabel('Time [s]');
title('Armature Current');






%% STEP 4: ANTI-WINDUP + FEEDFORWARD PID (FIXING THE 43% OVERSHOOT)
Kb = 15.0;             % Back-calculation anti-windup gain
x      = [0; 0];       % Reset motor to rest
int_e  = 0;
e_prev = 0;

w_aw = zeros(1, N);
i_aw = zeros(1, N);
v_aw = zeros(1, N);

for k = 1:N
    w_now = x(2);
    e     = w_ref(k) - w_now;

    % Derivative term
    der_e = (e - e_prev) / dt;

    % Feedforward voltage: pre-calculate the exact extra voltage needed for the load
    v_ff  = (Ra / Kt) * TL(k);

    % Desired (unsaturated) voltage
    v_unsat = Kp * e + Ki * int_e + Kd * der_e + v_ff;

    % Actual clamped voltage (what the 24V battery can really give)
    v_cmd = max(min(v_unsat, Vmax), -Vmax);

    % Anti-Windup (Back-Calculation): drain excess memory whenever saturated!
    int_e = int_e + (e + Kb * (v_cmd - v_unsat)) * dt;

    % Update motor physics
    x_dot = A * x + B_mat * [v_cmd; TL(k)];
    x     = x + x_dot * dt;

    w_aw(k) = x(2);
    i_aw(k) = x(1);
    v_aw(k) = v_cmd;
    e_prev  = e;
end

% Plot Old PID vs. New AW+FF PID
figure('Name', 'Step 4: Basic PID vs. Anti-Windup + Feedforward', 'Color', 'w');

subplot(3,1,1);
plot(t, w_ref, 'k--', 'LineWidth', 1.2); hold on;
plot(t, w_pid, 'b:', 'LineWidth', 1.5);
plot(t, w_aw, 'g', 'LineWidth', 1.8); grid on;
ylabel('Speed [rad/s]');
legend('Target', 'Basic PID (Windup)', 'AW + FF PID', 'Location', 'best');
title('Speed Comparison: Watch the Overshoot Disappear');

subplot(3,1,2);
plot(t, v_pid, 'm:', 'LineWidth', 1.2); hold on;
plot(t, v_aw, 'g', 'LineWidth', 1.5); grid on;
yline(Vmax, 'k:'); yline(-Vmax, 'k:');
ylabel('Voltage [V]');
title('Voltage Command Comparison');

subplot(3,1,3);
plot(t, i_pid, 'r:', 'LineWidth', 1.2); hold on;
plot(t, i_aw, 'g', 'LineWidth', 1.5); grid on;
ylabel('Current [A]'); xlabel('Time [s]');
title('Current Comparison');






%% STEP 5: QUANTITATIVE BENCHMARKING (BASIC PID VS. AW + FF PID)
m_pid = calc_metrics(t, w_pid, i_pid, 150.0, 0.1, 1.0);
m_aw  = calc_metrics(t, w_aw,  i_aw,  150.0, 0.1, 1.0);

BenchmarkTable = table( ...
    [m_pid.RiseTime;     m_aw.RiseTime], ...
    [m_pid.SettlingTime; m_aw.SettlingTime], ...
    [m_pid.Overshoot;    m_aw.Overshoot], ...
    [m_pid.LoadDip;      m_aw.LoadDip], ...
    [m_pid.ITAE;         m_aw.ITAE], ...
    [m_pid.PeakCurrent;  m_aw.PeakCurrent], ...
    'VariableNames', {'RiseTime_s', 'SettlingTime_s', 'Overshoot_pct', ...
    'LoadDip_rad_s', 'ITAE', 'PeakCurrent_A'}, ...
    'RowNames', {'1_Basic_PID', '2_AW_FF_PID'});

disp('=== BENCHMARK TABLE (STEP 5) ===');
disp(BenchmarkTable);

% Local helper function (MATLAB allows local functions at the very end of a script)
function m = calc_metrics(t, w, i, target, t_step, t_load)
dt = t(2) - t(1);

% 1. Rise Time (10% to 90% of target)
idx10 = find(t >= t_step & w >= 0.10 * target, 1, 'first');
idx90 = find(t >= t_step & w >= 0.90 * target, 1, 'first');
m.RiseTime = t(idx90) - t(idx10);

% 2. Settling Time (within ±2% band before load hits)
pre_load = (t >= t_step) & (t < t_load);
t_pre = t(pre_load);
w_pre = w(pre_load);
out_of_band = find(abs(w_pre - target) > 0.02 * target, 1, 'last');
if isempty(out_of_band)
    m.SettlingTime = 0;
else
    m.SettlingTime = t_pre(out_of_band) - t_step;
end

% 3. Overshoot (%)
max_w = max(w_pre);
m.Overshoot = max(0, (max_w - target) / target * 100);

% 4. Load Dip (max drop below target after t_load)
post_load = (t >= t_load);
m.LoadDip = max(0, target - min(w(post_load)));

% 5. ITAE (after t_step)
after_step = (t >= t_step);
t_rel = t(after_step) - t_step;
e_abs = abs(target - w(after_step));
m.ITAE = sum(t_rel .* e_abs) * dt;

% 6. Peak Current (absolute)
m.PeakCurrent = max(abs(i));
end

%% STEP 6: ROBUSTNESS TEST (+25% Ra, +50% J — NO RETUNING!)
Ra_hot  = Ra * 1.25;   % 1.5 Ohm (hot copper windings)
J_heavy = J  * 1.50;   % 0.003 kg*m^2 (heavier load)

A_rob = [-Ra_hot/La,  -Ke/La;
    Kt/J_heavy, -B/J_heavy];
B_rob = [1/La,  0;
    0,   -1/J_heavy];

x = [0; 0]; int_e = 0; e_prev = 0;
w_rob = zeros(1, N); i_rob = zeros(1, N);

for k = 1:N
    e     = w_ref(k) - x(2);
    der_e = (e - e_prev) / dt;
    v_ff  = (Ra / Kt) * TL(k);   % Controller STILL assumes nominal Ra = 1.2 Ohm!
    v_unsat = Kp * e + Ki * int_e + Kd * der_e + v_ff;
    v_cmd   = max(min(v_unsat, Vmax), -Vmax);
    int_e   = int_e + (e + Kb * (v_cmd - v_unsat)) * dt;

    x_dot = A_rob * x + B_rob * [v_cmd; TL(k)];
    x     = x + x_dot * dt;

    w_rob(k) = x(2);
    i_rob(k) = x(1);
    e_prev   = e;
end

m_rob = calc_metrics(t, w_rob, i_rob, 150.0, 0.1, 1.0);

RobustnessTable = table( ...
    [m_aw.RiseTime;     m_rob.RiseTime], ...
    [m_aw.SettlingTime; m_rob.SettlingTime], ...
    [m_aw.Overshoot;    m_rob.Overshoot], ...
    [m_aw.LoadDip;      m_rob.LoadDip], ...
    [m_aw.ITAE;         m_rob.ITAE], ...
    [m_aw.PeakCurrent;  m_rob.PeakCurrent], ...
    'VariableNames', {'RiseTime_s', 'SettlingTime_s', 'Overshoot_pct', ...
    'LoadDip_rad_s', 'ITAE', 'PeakCurrent_A'}, ...
    'RowNames', {'Nominal_Motor', 'Hot_Heavy_Motor'});

disp('=== ROBUSTNESS TABLE (STEP 6) ===');
disp(RobustnessTable);



open('dc_motor_simscape.slx')
