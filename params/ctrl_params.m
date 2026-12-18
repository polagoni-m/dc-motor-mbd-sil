% ctrl_params.m - controller calibration for MotorCtrl (script, runs in caller workspace).
% Values are inlined into the generated code (DefaultParameterBehavior = Inlined).
% Units: position rad (load side), velocity rad/s (load side), voltage V, current A, temperature degC.

Ts = 1e-3;                    % controller sample time [s] (1 kHz)
GEAR_N = 10;                  % gear ratio motor:load

% Velocity estimate: backward difference + first-order IIR low-pass
VEL_FILT_A = 0.2;             % IIR coefficient (time constant ~4 ms at 1 kHz)

% Outer position loop (P)
KP_POS = 15;                  % [1/s]

% Inner velocity loop (PI, clamping anti-windup)
KP_VEL = 2.0;                 % [V/(rad/s)]
KI_VEL = 52;                  % [V/rad]

% Voltage and current limiting
VBUS_FRAC = 0.95;             % max usable fraction of bus voltage
I_LIM = 5;                    % current limit enforced by back-EMF voltage clamp [A]
R_HAT = 1.0;                  % armature resistance estimate [ohm]
KE_HAT = 0.05;                % back-EMF constant estimate [V/(rad/s) motor side]

% Supervisor (Stateflow) parameters - typed to match chart data
V_MAX    = single(22);        % voltage limit in RUN [V]
V_LIMP   = single(12);        % voltage limit in LIMP [V]
VEL_MAX  = single(20);        % velocity reference limit in RUN [rad/s]
VEL_LIMP = single(5);         % velocity reference limit in LIMP [rad/s]
I_TRIP   = single(8);         % overcurrent trip threshold [A]
N_OC     = uint16(5);         % overcurrent debounce [samples]
VBUS_MIN = single(18);        % undervoltage threshold [V]
N_UV     = uint16(10);        % undervoltage debounce [samples]
T_WARN   = single(80);        % LIMP entry temperature [degC]
T_HYST   = single(5);         % LIMP exit hysteresis [degC]
T_TRIP   = single(100);       % over-temperature trip [degC]
E_TRACK  = single(0.5);       % tracking-error fault threshold [rad]
N_TRK    = uint16(500);       % tracking-error debounce [samples]
N_INIT   = 50;                % INIT dwell [samples]
