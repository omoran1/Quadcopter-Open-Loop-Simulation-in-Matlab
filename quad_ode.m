function xdot = quad_ode(t, x, p)
    % x = [pos(3) vel(3) eul(3) omega(3)]
    pos   = x(1:3);
    vel   = x(4:6);
    phi   = x(7);
    theta = x(8);
    psi   = x(9);
    omega = x(10:12);


    % Call Functions created symbolically
    T  = T_sym_fun(p.g,p.m,p.Omega,t);
    % T  = -(p.m*p.g + sin(pi*t));

    % M_sym_fun(J11,J22,J33,g,m,omega,t)
    tau = M_sym_fun(p.J(1,1),p.J(2,2), p.J(3,3), p.g,p.m,p.Omega,t);
    tau = tau(:);
    % tau = [0; 0;0];
        
    % Rotation matrix R = Rz(psi)*Ry(theta)*Rx(phi) (body->inertial)
    R_psi = [ cos(psi) -sin(psi) 0;
           sin(psi)  cos(psi) 0;
           0         0        1];
    R_theta = [ cos(theta) 0 sin(theta);
           0          1 0;
          -sin(theta) 0 cos(theta)];
    R_phi = [ 1 0        0;
           0 cos(phi) -sin(phi);
           0 sin(phi)  cos(phi)];
    % R = R_psi*R_theta*R_phi;
    R = R_phi*R_theta*R_psi;
    % Translational acceleration (NED-like sign you used: +g in +p3)
    acc = -R' * [0; 0; T/p.m] + [0; 0; p.g]; % Using R (Body->Inertial)
    % Euler angle rates from body rates (avoid theta = +-90deg)
    omega = omega(:);
    W = [1  sin(phi)*tan(theta)  cos(phi)*tan(theta);
         0  cos(phi)            -sin(phi);
         0  sin(phi)/cos(theta)  cos(phi)/cos(theta)];
    eul_dot = W*omega;  % [phi_dot; theta_dot; psi_dot]
    % Rigid-body rotational dynamics
    omega_dot = p.J \ (tau - cross(omega, p.J*omega));
    % Assemble xdot
    xdot = [vel;
            acc;
            eul_dot;
            omega_dot];
end