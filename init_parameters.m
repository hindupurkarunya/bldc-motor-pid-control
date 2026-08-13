%% BLDC Motor Drive - Parameter Initialization
% Run this script before opening/simulating BLDC_motor_control.slx
% Sets motor, inverter, and PID controller parameters into the base
% workspace so the Simulink model can reference them.
%
% NOTE: This repo documents the Simulink model built for this project.
% Add your exported BLDC_motor_control.slx into the matlab/ folder
% alongside this script (see matlab/README.md for details).

%% Motor electrical & mechanical parameters
motor.Rs   = 2.8;        % Stator resistance (Ohm)
motor.Ls   = 8.5e-3;     % Stator inductance (H)
motor.J    = 0.0008;     % Rotor inertia (kg.m^2)
motor.B    = 0.0001;     % Friction coefficient (N.m.s)
motor.polePairs = 4;     % Number of pole pairs
motor.Ke   = 0.085;      % Back-EMF constant (V.s/rad)
motor.Kt   = 0.085;      % Torque constant (N.m/A)

%% Inverter / DC bus
inverter.Vdc = 48;       % DC bus voltage (V)
inverter.switchingFreq = 20e3;  % PWM switching frequency (Hz)

%% PID controller gains (tuned for fast transient response)
pid.Kp = 0.45;
pid.Ki = 12.0;
pid.Kd = 0.002;
pid.sampleTime = 5e-5;   % Discrete PID sample time (s), matches model

%% Reference / test profile
sim.referenceSpeedRPM = 1000;   % Step target speed
sim.loadTorqueStepTime = 0.6;   % Time (s) at which load disturbance is applied
sim.loadTorqueNm = 0.5;         % Applied load torque (N.m)
sim.rampTargetRPM = 1000;
sim.rampDurationS = 0.5;
sim.stopTime = 2.0;             % Total simulation time (s)

%% Push to base workspace for Simulink
assignin('base', 'motor', motor);
assignin('base', 'inverter', inverter);
assignin('base', 'pid', pid);
assignin('base', 'sim', sim);

fprintf('Parameters loaded. Open BLDC_motor_control.slx and run the model.\n');
