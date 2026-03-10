clear all; close all; clc;

syms omega t m g J11 J22 J33 real
p1 = cos(omega*t);

p2 = sin(omega*t);
p2_dot = diff(p2,t, 1);
matlabFunction(p2_dot, 'File','sym_p2_dot');
acc_1 = diff(p1, t, 2);
acc_2 = diff(p2, t, 2);
acc_3 = 0;

% f = ma
f1 = m*acc_1;
f2 = m*acc_2;
f3 = m*(acc_3+g);

T = sqrt(f1^2+f2^2+f3^2);
matlabFunction(T, 'File', 'T_sym_fun');

theta = atan2(f1, f3);
matlabFunction(theta, 'File','theta_fun');
phi = atan2(-f2, sqrt(f1^2+f3^2));
matlabFunction(phi, 'File','phi_fun');

% theta angle
theta_dot = diff(theta, t, 1);

%phi angle
phi_dot = diff(phi, t, 1);

S = [1, 0,        -sin(theta);
     0, cos(phi),   sin(phi)*cos(theta);
     0, -sin(phi),     cos(phi)*cos(theta)];

% psi = 0, psi_dot = 0;
psi_dot = 0;
angle_vec = [phi_dot; theta_dot; psi_dot];
theta_ddot = diff(theta, t, 2);
phi_ddot = diff(phi, t, 2);

omega_vec = S * [phi_dot; theta_dot; psi_dot];
matlabFunction(omega_vec, 'File', 'calc_omega_sym');

% Rotational Dynamics 
omega_dot = diff(omega_vec, t);
J_mat = diag([J11, J22, J33]); % Create symbolic diagonal matrix

M = J_mat * omega_dot + cross(omega_vec, J_mat * omega_vec);

% pass J components as scalars to avoid matrix error
matlabFunction(M, 'File', 'M_sym_fun', 'Vars', {J11, J22, J33, g, m, omega, t});
