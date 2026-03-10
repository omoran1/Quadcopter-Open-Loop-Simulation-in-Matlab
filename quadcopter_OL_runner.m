%% Open Loop controller (not really controller)

clear all; close all; clc;

% Parameters
p.m = 1;
p.g = 9.81;
p.J = diag([0.01, 0.01, 0.02]);
p.Omega = .1*2*pi; %
t0 = 0;

% Initial Conditions for p1=cos(Omega*t), p2=sin(Omega*t) at t=0
% % Initial state: [p1 p2 p3 p1_dot p2_dot p3_dot phi theta psi w1 w2 w3]
x0 = zeros(12,1);
% Calculate Initial Tilt
theta_0 = theta_fun(p.g, p.m, p.Omega, t0); % Initial theta

sigma =0; % set to 0 to turn off disturbnace

x0(1) = 1.0 + sigma*randn;            % p_1(0) = p_{1,d} (0)
x0(2) = 0 + sigma*randn;
x0(3) = 0 + sigma*randn;
x0(4) = 0;
x0(5) = sym_p2_dot(p.Omega,t0); %p2_dot
x0(6) = 0;
x0(7) = phi_fun(p.g, p.m, p.Omega, t0);   % Roll (phi)
x0(8) = theta_fun(p.g, p.m, p.Omega, t0); % Pitch (theta)
x0(9) = 0;

omega0  = calc_omega_sym(p.g,p.m,p.Omega,t0);
x0(10) = omega0(1); % roll phi
x0(11) = omega0(2);  % pitch-theta
x0(12) = omega0(3);    % yaw psi

% x0 = zeros(12,1); % overwrite IC for Q1


% Simulation
tspan = 0:0.1:10;
opts = odeset('RelTol',.00001, 'AbsTol', .000001);
[t, x] = ode45(@(t,x) quad_ode(t, x, p), tspan, x0, opts);

%%
% Extract Time and States if launching simulink file
% out = sim('quadcopter_OL');
% x = real(squeeze(out.x.Data));
% t = real(squeeze(out.t.Data));  % Time vector
% T = real(squeeze(out.T.Data));  % Thrust vector
% M =real(squeeze(out.M.Data));  % Moment vector

time_sim = t; 
% states: [p1 p2 p3  v1 v2 v3  psi theta phi  w1 w2 w3]
p1 = x(:,1); p2 = x(:,2); p3 = x(:,3);
v1 = x(:,4); v2 = x(:,5); v3 = x(:,6);
psi_sim   = x(:,7);
theta_sim = x(:,8);
phi_sim   = x(:,9);

% Calculate Reference Circle for comparison
t_ref = linspace(0, max(time_sim), 101);
p1_ref = cos(p.Omega * t_ref);
p2_ref = sin(p.Omega * t_ref);

% 3D Trajectory 
figure(1); clf;
set(gcf, 'Color', 'w');
plot3(p1, p2, p3, 'b', 'LineWidth', 2); hold on;
plot3(p1_ref, p2_ref, zeros(size(t_ref)), 'r--', 'LineWidth', 1); % Reference
grid on; axis equal; view(3);

% Add Velocity Quivers 
skip = floor(length(time_sim)/30); % Plot arrows
quiver3(p1(1:skip:end), p2(1:skip:end), p3(1:skip:end), ...
        v1(1:skip:end), v2(1:skip:end), v3(1:skip:end), 0.5, 'Color', [0.4 0.4 0.4]);

xlabel('$p_1$ (North) [m]', 'Interpreter', 'latex');
ylabel('$p_2$ (East) [m]', 'Interpreter', 'latex');
zlabel('$p_3$ (Down) [m]', 'Interpreter', 'latex');
title('\textbf{Section 3.a: Quadcopter 3D Trajectory}', 'Interpreter', 'latex');
legend('Actual Path', 'Desired Path', 'Velocity Vectors', 'Location', 'best');

% Euler Angles vs Time 
figure(2); clf;
set(gcf, 'Color', 'w');
plot(time_sim, rad2deg(phi_sim), 'r', 'LineWidth', 1.5); hold on;
plot(time_sim, rad2deg(theta_sim), 'b', 'LineWidth', 1.5);
grid on;
xlabel('Time [s]', 'Interpreter', 'latex');
ylabel('Angle [deg]', 'Interpreter', 'latex');
title('\textbf{Section 3.b: Attitude Tracking (Roll and Pitch)}', 'Interpreter', 'latex');
legend('Roll ($\phi$)', 'Pitch ($\theta$)', 'Interpreter', 'latex');

% Planar Drift 
figure(3); clf;
set(gcf, 'Color', 'w');
plot(p1_ref, p2_ref, 'r--', 'LineWidth', 1); hold on;
plot(p1, p2, 'b', 'LineWidth', 2);
axis equal; grid on;
xlabel('$p_1$ (North)', 'Interpreter', 'latex');
ylabel('$p_2$ (East)', 'Interpreter', 'latex');
title('\textbf{Top-Down View: Path Following Accuracy}', 'Interpreter', 'latex');