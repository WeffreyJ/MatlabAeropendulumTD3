A = [-0.135 -22.07; 1 0];
B = [30;0]; C = [1 0]; D = 0;

% Pole placement
K_pp = place(A,B,[-2+2i -2-2i]);

% LQR
Q = diag([10 1]); R = 0.1;
[K_lqr,~,cl_poles] = lqr(A,B,Q,R);

% Step responses
sys_pp  = ss(A-B*K_pp,B,C,D);
sys_lqr = ss(A-B*K_lqr,B,C,D);
step(sys_pp,'b',sys_lqr,'r')
legend('Pole placement','LQR')



%%%%%Actual script beginnings for model with 15 deg op point

%% Extract plant (use your linsys2 directly)
A = linsys2.A;
B = linsys2.B;

% Output: angle = state #2 (named "Integrator:A" in your printout)
C = [0 1 0];
D = 0;

%% Quick sanity checks
% controllability
Co = ctrb(A,B);
assert(rank(Co)==size(A,1), 'System not controllable with given B.');

% open-loop poles (just to see where we start)
disp('Open-loop poles:'), disp(eig(A).')

%% --- Pole placement design ---
% Choose desired closed-loop poles:
%   - a moderately fast real pole for the motor state
%   - a ζ≈0.7 pair for the pendulum (faster & well-damped vs open-loop)
p_pp = [ -20,  -4 + 4j,  -4 - 4j ];

K_pp = place(A,B,p_pp);
Acl_pp = A - B*K_pp;

% Reference prefilter for u = -Kx + kr*r to track angle step
kr_pp = -1/(C*((Acl_pp)\B));   % = -1/(C*(A-BK)^(-1)*B)

% Closed-loop (from r -> y)
sys_pp = ss(Acl_pp, B*kr_pp, C, 0);

%% --- LQR design ---
% Heavier weight on angle (state 2), moderate on rate (state 3),
% small on motor state (state 1) to avoid overdriving the actuator.
Q = diag([1e-3, 40, 3]);   % tune as needed
R = 0.5;                   % input penalty (tune)

[K_lqr,~,cl_poles] = lqr(A,B,Q,R);
Acl_lqr = A - B*K_lqr;

kr_lqr = -1/(C*((Acl_lqr)\B));
sys_lqr = ss(Acl_lqr, B*kr_lqr, C, 0);

%% --- Compare step responses (angle tracking) ---
figure; step(sys_pp, sys_lqr, 3);
legend('Pole placement','LQR'); grid on;
title('Angle step (r \rightarrow \theta)');

%% --- Inspect results ---
disp('PP poles:'),   disp(eig(Acl_pp).')
disp('LQR poles:'),  disp(eig(Acl_lqr).')
disp('K_pp = '),     disp(K_pp)
disp('K_lqr = '),    disp(K_lqr)
disp('kr_pp = '),    disp(kr_pp)
disp('kr_lqr = '),   disp(kr_lqr)
