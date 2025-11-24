cartpend_params;   % load parameters

Kr = Kt / Ra;      % motor gain shortcut

% Linear model
den = M*m*l^2 + (M + m)*I;

A = [ 0                                  0                       1                                    0;
      0                                  0                       0                                    1;
      0      (m^2*l^2*g)/den   -(c + Kr*Kb/r1^2)*(I+m*l^2)/den   -b*m*l/den;
      0   (M+m)*m*g*l/den       -m*l*c/den                       -(b*(M+m))/den ];

B = [ 0;
      0;
      (I + m*l^2)*Kr/(r1*den);
      m*l*Kr/(r1*den) ];

% C for LQR design: we can keep full output
C = eye(4);
D = zeros(4,1);

sys = ss(A,B,C,D);

%%%%Check stability, controllability, observability%%%%
eig(A)
Co = ctrb(A,B);
Ob = obsv(A,C);
rank(Co), rank(Ob)

%%%Design LQR controller%%%
Q = diag([1700 1700 100 100]);
R = 1;
K = lqr(A,B,Q,R);
k1=K(1);
k2=K(2);
k3=K(3);
k4=K(4);

%%%Kalman filter design%%%
% Measurement matrix: measuring x and theta only
C_meas = [1 0 0 0;
          0 1 0 0];

D_meas = zeros(2,1);

sysC = ss(A, B, C_meas, D_meas);

% Noise covariances
Qf = 0.1 ;   % process noise
Rf = 0.01 ;  % measurement noise

[kest, L, P] = kalman(sysC, Qf, Rf);

% Save variables needed by Simulink
assignin('base','A',A);
assignin('base','B',B);
assignin('base','C_meas',C_meas);
assignin('base','L',L);
assignin('base','Ts',0.001);   % example sample time for observer
