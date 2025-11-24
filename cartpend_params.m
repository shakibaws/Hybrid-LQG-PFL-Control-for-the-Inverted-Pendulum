Ra = 12.5; %Armature resistance
Kt = 0.031;%Motor torque constant
Kb = 0.031;%Back-EMF constant
r1 = 0.006;%Pulley / drum radius
r2 = 1;%scaling factor

m  = 0.10;%Pendulum mass
M  = 0.14;%Cart mass
l  = 0.30;%Center-of-mass distance of pendulum
I  = 0.0000036;%Pendulum moment of inertia
c  = 0.63;%Cart viscous friction coefficient
b  = 0.000078;%Pendulum viscous damping coefficient
g  = 9.81;%gravity
Ts=0.01;%sampling time