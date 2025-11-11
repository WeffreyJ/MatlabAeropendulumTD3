%% pendulum_init.m  –  Parameter/initialization script
% Physical parameters
l   = 0.5;          % m  (rod length)
m   = 0.1;          % kg (rod mass)
M   = 0.1;          % kg (motor/prop mass)
g   = 9.81;         % m/s^2
b   = 4.5e-3;       % N·m·s  (viscous friction)

epsTau = l;  % moment arm = full pendulum length (unless offset)


% Operating-point values
T_eq   = 0.19043;          % Nm (from your linearization)
l      = 0.5;              % m  (moment arm)
kF     = 1e-6;             % N·s^2/rad^2  (estimate or measured)
tau_m  = 0.0232;           % s  (motor time constant)
Kmotor = 47.22;            % (rad/s)/V

omega_eq    = sqrt(T_eq/(l*kF));
E_eq        = omega_eq / Kmotor;
K_tau_omega = 2*l*kF*omega_eq;     % dT/dω at op point

% choose a small roll-off to make the inverse proper (10–30% of tau_m)
tau_f = 0.003;   % seconds (e.g., 0.003–0.007)

% Total moment of inertia about pivot
Jt  = 0;            % extra bearing inertia if given
JM  = 0;            % rotor inertia if given
J   = Jt + JM + m*l^2/3 + M*l^2;

% Gravity torque term
G   = g * l * (m/2 + M);    % N·m per sin(theta)

% Nonlinear coefficients (as in text)
a1  = b/J;                                   % 0.135
a0  = g*l*(m/2 + M)/J;                        % 22.073
b0  = 1/J;                                    % 30.0

% Operating equilibrium
theta_eq = deg2rad(15);                       % rad
T_eq     = a0*sin(theta_eq)/b0;               % 0.19043 Nm

% Motor dynamics  (0.0232 dω + ω = 47.22 E)
motor_tau = 0.0232;        % s
motor_gain= 47.22;         % (rad/s)/V

% Initial conditions (for small perturbation about 15°)
theta0 = theta_eq;
omega0 = 0;

% For linear controller design
A = [0 1; -a0*cos(theta_eq) -a1];
B = [0; b0];
C = eye(2);
D = [0; 0];


%This part is only for offseting gain for the controller response in
%simulink closed loop

kr = -1/( [1 0]*inv(A-B*K_lqr)*B );
