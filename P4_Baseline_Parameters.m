%% ME 7673 - P4 HEV Baseline Parameters
% Advanced Mechanical System Control
%
% Source: MathWorks P4 Hybrid Electric Vehicle Reference Model
%
% Purpose:
% Defines baseline vehicle, battery, electric motor,
% differential, and wheel parameters used during
% development of the nonlinear vehicle model.
%
% Note:
% SOC0 = 0.60 is the baseline initialization value.
% The final four-case controller comparison uses
% v(0) = 18 m/s and SOC(0) = 0.55, as specified
% separately in P4_Constrained_Lyapunov.m.
%
% This script supports model development and is not
% the main final controller simulation.


%% Vehicle Parameters

m = 1623;              % Vehicle mass [kg]
Cd = 0.23;             % Aerodynamic drag coefficient
Af = 2.27;             % Frontal area [m^2]
g = 9.81;              % Gravitational acceleration [m/s^2]

%% Battery Parameters

Q_Ah = 5.3;            % Battery rated capacity [Ah]
SOC0 = 0.60;           % Initial battery SOC [fraction]
Ns = 72;               % Number of series cells
Np = 1;                % Number of parallel cells

%% Electric Motor Parameters

% Motor speed breakpoints [rad/s]
omega_bp = [0 52.36 104.72 150 157.08 209.44 ...
    261.80 314.16 366.52 418.88 471.24 ...
    523.60 575.96 628.32];

% Maximum motor torque [Nm]
Tmax_bp = [200 200 200 200 190.99 143.24 ...
    114.59 95.49 81.85 71.62 63.66 ...
    57.30 52.09 47.75];

% Minimum motor torque [Nm]
Tmin_bp = -Tmax_bp;

% Battery voltage breakpoints [V]
V_bp = [100 162.5 225 287.5 350];
%% Rear Differential Parameters

rearDiffRatio = 3.32;      % Carrier-to-driveshaft ratio
rearDiffEff = 0.98;        % Constant efficiency
rearDiffInertia = 0.1;     % Carrier inertia [kg*m^2]
rearDiffDamping = 0.001;   % Carrier damping [N*m*s/rad]
%% Display Confirmation


%% Rear Wheel Parameters

r_w = 0.327;            % Loaded rear wheel radius [m]
r_unloaded = 0.336;     % Unloaded wheel radius [m]
J_w = 0.8;              % Individual rear wheel inertia [kg*m^2]
L_relax = 0.15;         % Tire relaxation length [m]
Crr = 0.01;             % Rear tire rolling resistance coefficient
disp('P4 HEV baseline parameters loaded successfully.')
