function cat = scenario_catalog()
%SCENARIO_CATALOG Closed-loop MIL test stimuli.
%   Each stimulus is a piecewise-constant table [t value; ...] applied to a
%   MotorSys root inport (Interpolate = off). Event times are shifted half a
%   plant step earlier (see make_external_input) so the 1 kHz controller
%   sample at the nominal event time always sees the new value.

base = struct('pos_cmd', [0 0], 'enable_req', [0 0; 0.1 1], 'reset_req', [0 0], ...
              'load_torque', [0 0], 'vbus', [0 24], 'i_bias', [0 0], 'temp_bias', [0 0]);

cat = struct();

% 1 rad position step after enable
s = base; s.stop = 1.5;
s.pos_cmd = [0 0; 0.2 1];
cat.step = s;

% load torque disturbance at standstill (0.5 N*m at the load shaft)
s = base; s.stop = 1.5;
s.load_torque = [0 0; 0.5 0.5];
cat.disturbance = s;

% current-sensor fault injection: 3 ms glitch (no trip), then sustained,
% reset while enabled (ignored), proper reset sequence, re-enable
s = base; s.stop = 1.2;
s.i_bias = [0 0; 0.300 10; 0.303 0; 0.500 10; 0.700 0];
s.enable_req = [0 0; 0.1 1; 0.8 0; 1.0 1];
s.reset_req = [0 0; 0.750 1; 0.760 0; 0.900 1; 0.910 0];
cat.overcurrent = s;

% bus undervoltage: 5 ms dip (no trip), then sustained drop to 15 V
s = base; s.stop = 1.0;
s.vbus = [0 24; 0.300 15; 0.305 24; 0.500 15];
cat.undervoltage = s;

% temperature rises into LIMP during a move, motion in LIMP, cools into the
% 75-80 degC hysteresis band (must stay in LIMP), then below 75 degC (back to RUN)
s = base; s.stop = 2.0;
s.pos_cmd = [0 0; 0.2 1; 0.8 0];
s.temp_bias = [0 0; 0.6 60; 1.5 52; 1.7 45];
cat.limp = s;

% over-temperature trip
s = base; s.stop = 0.8;
s.temp_bias = [0 0; 0.4 80];
cat.overtemp = s;

% overload beyond the current-limited torque -> tracking-error fault
s = base; s.stop = 1.5;
s.load_torque = [0 0; 0.3 4];
cat.overload = s;

% enable / disable / re-enable with a move in between; enable refused at low bus
s = base; s.stop = 1.2;
s.vbus = [0 15; 0.15 24];
s.enable_req = [0 0; 0.1 1; 0.6 0; 0.8 1];
s.pos_cmd = [0 0; 0.2 0.5];
cat.enable = s;
end
