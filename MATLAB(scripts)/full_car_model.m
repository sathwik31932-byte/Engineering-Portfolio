% Full Car Ride Model (7-DOF)
clear; clc; close all;

%% Parameters (From provided table)
M = 1500;       % Sprung mass (kg)
m1 = 59;        % Unsprung mass front left (kg)
m2 = 59;        % Unsprung mass front right (kg)
m3 = 59;        % Unsprung mass rear right (kg)
m4 = 59;        % Unsprung mass rear left (kg)

K1 = 35000;     % Front left suspension stiffness (N/m)
K2 = 35000;     % Front right suspension stiffness (N/m)
K3 = 28000;     % Rear right suspension stiffness (N/m)
K4 = 28000;     % Rear left suspension stiffness (N/m)

C1 = 1100;      % Front left suspension damping (Ns/m)
C2 = 1100;      % Front right suspension damping (Ns/m)
C3 = 1000;      % Rear right suspension damping (Ns/m)
C4 = 1000;      % Rear left suspension damping (Ns/m)

Kt1 = 190000;   % Tire stiffness front left (N/m)
Kt2 = 190000;   % Tire stiffness front right (N/m)
Kt3 = 190000;   % Tire stiffness rear right (N/m)
Kt4 = 190000;   % Tire stiffness rear left (N/m)

Iyy = 460;      % Pitch moment of inertia (kg*m^2)
Ixx = 2100;     % Roll moment of inertia (kg*m^2)

a = 1.4;        % Distance from CG to front axle (m)
b = 1.7;        % Distance from CG to rear axle (m)
c = 1.25;       % Distance from CG to left side (m)
d = 1.25;       % Distance from CG to right side (m)

%% Mass Matrix [M]
M_mat = diag([M, Iyy, Ixx, m1, m2, m3, m4]);

%% Stiffness Matrix [K]
% State vector: q = [Xc; theta_y; theta_x; X1; X2; X3; X4]
K_mat = zeros(7, 7);

% Row 1: Xc (Heave)
K_mat(1,1) = K1 + K2 + K3 + K4;
K_mat(1,2) = -a*K1 - a*K2 + b*K3 + b*K4;
K_mat(1,3) = c*K1 - d*K2 - d*K3 + c*K4;
K_mat(1,4) = -K1;
K_mat(1,5) = -K2;
K_mat(1,6) = -K3;
K_mat(1,7) = -K4;

% Row 2: theta_y (Pitch)
K_mat(2,1) = K_mat(1,2);
K_mat(2,2) = a^2*K1 + a^2*K2 + b^2*K3 + b^2*K4;
K_mat(2,3) = -a*c*K1 + a*d*K2 - b*d*K3 + b*c*K4;
K_mat(2,4) = a*K1;
K_mat(2,5) = a*K2;
K_mat(2,6) = -b*K3;
K_mat(2,7) = -b*K4;

% Row 3: theta_x (Roll)
K_mat(3,1) = K_mat(1,3);
K_mat(3,2) = K_mat(2,3);
K_mat(3,3) = c^2*K1 + d^2*K2 + d^2*K3 + c^2*K4;
K_mat(3,4) = -c*K1;
K_mat(3,5) = d*K2;
K_mat(3,6) = d*K3;
K_mat(3,7) = -c*K4;

% Rows 4-7: Unsprung masses (X1, X2, X3, X4)
K_mat(4,4) = K1 + Kt1; K_mat(4,1) = -K1; K_mat(4,2) = a*K1; K_mat(4,3) = -c*K1;
K_mat(5,5) = K2 + Kt2; K_mat(5,1) = -K2; K_mat(5,2) = a*K2; K_mat(5,3) = d*K2;
K_mat(6,6) = K3 + Kt3; K_mat(6,1) = -K3; K_mat(6,2) = -b*K3; K_mat(6,3) = d*K3;
K_mat(7,7) = K4 + Kt4; K_mat(7,1) = -K4; K_mat(7,2) = -b*K4; K_mat(7,3) = -c*K4;

%% Damping Matrix [C]
C_mat = zeros(7, 7);
% Structure matches K_mat but applies to damping coefficients, tires have no damping
C_mat(1,1) = C1 + C2 + C3 + C4;
C_mat(1,2) = -a*C1 - a*C2 + b*C3 + b*C4;
C_mat(1,3) = c*C1 - d*C2 - d*C3 + c*C4;
C_mat(1,4) = -C1; C_mat(1,5) = -C2; C_mat(1,6) = -C3; C_mat(1,7) = -C4;

C_mat(2,1) = C_mat(1,2);
C_mat(2,2) = a^2*C1 + a^2*C2 + b^2*C3 + b^2*C4;
C_mat(2,3) = -a*c*C1 + a*d*C2 - b*d*C3 + b*c*C4;
C_mat(2,4) = a*C1; C_mat(2,5) = a*C2; C_mat(2,6) = -b*C3; C_mat(2,7) = -b*C4;

C_mat(3,1) = C_mat(1,3);
C_mat(3,2) = C_mat(2,3);
C_mat(3,3) = c^2*C1 + d^2*C2 + d^2*C3 + c^2*C4;
C_mat(3,4) = -c*C1; C_mat(3,5) = d*C2; C_mat(3,6) = d*C3; C_mat(3,7) = -c*C4;

C_mat(4,4) = C1; C_mat(4,1) = -C1; C_mat(4,2) = a*C1; C_mat(4,3) = -c*C1;
C_mat(5,5) = C2; C_mat(5,1) = -C2; C_mat(5,2) = a*C2; C_mat(5,3) = d*C2;
C_mat(6,6) = C3; C_mat(6,1) = -C3; C_mat(6,2) = -b*C3; C_mat(6,3) = d*C3;
C_mat(7,7) = C4; C_mat(7,1) = -C4; C_mat(7,2) = -b*C4; C_mat(7,3) = -c*C4;

%% Forcing Matrix [F]
% Road input vector: u = [Xg1; Xg2; Xg3; Xg4]
F_mat = zeros(7, 4);
F_mat(4, 1) = Kt1;
F_mat(5, 2) = Kt2;
F_mat(6, 3) = Kt3;
F_mat(7, 4) = Kt4;

%% State Space Representation
% x = [q; q_dot] -> x_dot = A*x + B*u
A = [zeros(7, 7), eye(7); 
     -M_mat\K_mat, -M_mat\C_mat];
B = [zeros(7, 4); 
     M_mat\F_mat];
C_sys = eye(14); % Output all states
D_sys = zeros(14, 4);

% Create state-space model object
sys = ss(A, B, C_sys, D_sys);
sys.StateName = {'Xc', 'theta_y', 'theta_x', 'X1', 'X2', 'X3', 'X4', ...
                 'Xc_dot', 'theta_y_dot', 'theta_x_dot', 'X1_dot', 'X2_dot', 'X3_dot', 'X4_dot'};

%% Natural Frequencies
% Calculate undamped natural frequencies from eigenvalues of M^-1 * K
[V_eig, D_eig] = eig(M_mat \ K_mat);
eigenvalues = diag(D_eig);
omega_n = sqrt(eigenvalues); % Natural frequencies in rad/s
f_n = omega_n / (2*pi); % Natural frequencies in Hz

% Sort frequencies
[f_n_sorted, idx] = sort(f_n);

fprintf('\n--- Undamped Natural Frequencies ---\n');
for i = 1:length(f_n_sorted)
    fprintf('Mode %d: %.2f Hz (%.2f rad/s)\n', i, f_n_sorted(i), omega_n(idx(i)));
end

%% Simulation Setup
V = 20; % Car speed in m/s (approx 72 km/h)
t_delay = (a + b) / V; % Time delay for rear wheels

t = 0:0.01:5; % Time vector (5 seconds)
u = zeros(length(t), 4); % Input road profile matrix

% Define a road bump (0.1m height, 0.5s duration)
bump_duration = 0.5;

% Generate inputs for front wheels (assume symmetric bump on both sides)
bump_idx = t <= bump_duration;
u(bump_idx, 1) = 0.1 * sin(pi * t(bump_idx) / bump_duration); % Xg1 (Front Left)
u(bump_idx, 2) = 0.1 * sin(pi * t(bump_idx) / bump_duration); % Xg2 (Front Right)

% Generate inputs for rear wheels based on delay: Xg4(t) = Xg1(t - t_delay)
for i = 1:length(t)
    if t(i) >= t_delay && t(i) <= (t_delay + bump_duration)
        % Evaluate the same bump function shifted by t_delay
        u(i, 4) = 0.1 * sin(pi * (t(i) - t_delay) / bump_duration); % Xg4 (Rear Left)
        u(i, 3) = 0.1 * sin(pi * (t(i) - t_delay) / bump_duration); % Xg3 (Rear Right)
    end
end

%% Run Simulation
% Define initial conditions (all states start at 0)
x0 = zeros(14, 1);

% Define the ODE function using an anonymous function.
% We use interp1 to find the input value at time t_sim.
ode_fun = @(t_sim, x) A * x + B * interp1(t, u, t_sim, 'linear', 'extrap')';

% Solve using ode45
[t_out, x] = ode45(ode_fun, t, x0);

% The output 'y' matches the states 'x' since C_sys is the identity matrix
y = x;

%% Plotting the Response
figure('Name', 'Sprung Mass Response', 'NumberTitle', 'off', 'Position', [100 100 800 600]);

subplot(3, 1, 1);
plot(t, y(:, 1), 'LineWidth', 1.5, 'Color', 'b');
title('Heave Displacement (X_c)');
xlabel('Time (s)'); ylabel('Displacement (m)');
grid on;

subplot(3, 1, 2);
plot(t, y(:, 2), 'LineWidth', 1.5, 'Color', 'r');
title('Pitch Angle (\theta_y)');
xlabel('Time (s)'); ylabel('Angle (rad)');
grid on;

subplot(3, 1, 3);
plot(t, y(:, 3), 'LineWidth', 1.5, 'Color', 'k');
title('Roll Angle (\theta_x)');
xlabel('Time (s)'); ylabel('Angle (rad)');
grid on;

figure('Name', 'Unsprung Mass Response', 'NumberTitle', 'off', 'Position', [150 150 800 400]);
plot(t, y(:, 4), 'b-', t, y(:, 5), 'r--', t, y(:, 6), 'g-.', t, y(:, 7), 'k:', 'LineWidth', 1.2);
title('Wheel Displacements (X_1, X_2, X_3, X_4)');
legend('Front Left (X_1)', 'Front Right (X_2)', 'Rear Right (X_3)', 'Rear Left (X_4)');
xlabel('Time (s)'); ylabel('Displacement (m)');
grid on;
