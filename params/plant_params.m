% plant_params.m - DC motor + gearbox + winding thermal model (script).
% Simple lumped-parameter model; numbers are representative of a small
% 24 V brushed servo motor, not a specific datasheet.

DT_PLANT = 1e-4;              % plant solver step (ode4) [s]
R_A   = 1.0;                  % armature resistance [ohm]
L_A   = 1e-3;                 % armature inductance [H]
K_T   = 0.05;                 % torque constant [N*m/A]
K_E   = 0.05;                 % back-EMF constant [V/(rad/s)]
J_M   = 1e-4;                 % total inertia reflected to motor shaft [kg*m^2]
B_M   = 1e-4;                 % viscous friction at motor shaft [N*m*s/rad]
N_GEAR_PLANT = 10;            % gear ratio motor:load
ENC_CPR = 8192;               % encoder counts per motor revolution (quadrature)
R_TH  = 2.0;                  % winding-to-ambient thermal resistance [K/W]
C_TH  = 2.0;                  % winding thermal capacitance [J/K]
T_AMB = 25;                   % ambient temperature [degC]
