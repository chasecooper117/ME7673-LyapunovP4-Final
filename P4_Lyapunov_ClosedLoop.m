
%% ME 7673 - Lyapunov Closed-Loop Simulation
% Advanced Mechanical System Control
%
% Purpose:
% Evaluate the proportional Lyapunov-based controller
% under larger initial velocity and SOC errors.
%
% Initial conditions:
% Vehicle velocity = 15 m/s
% Battery SOC = 40%
%
% Reference conditions:
% Vehicle velocity = 20 m/s
% Battery SOC = 60%
%
% Motor torque is limited using the calibrated
% torque-speed envelope.
%
% Engine-equivalent wheel force is not constrained
% by the sixth-gear engine-force envelope.
%
% No external resistance disturbance is applied.
%
% This is a separate validation experiment.
% The final four-case controller comparison is
% performed in P4_Constrained_Lyapunov.m.

clearvars;
clc;

%% Load baseline data
P4_Baseline_Parameters
maps = load('P4_Battery_Maps.mat');
%% Model parameters
p.m = m;
p.kd = 0.5 * 1.225 * Cd * Af;
p.Froll = 0.01 * m * g;
p.r = r_w;
p.ratio = rearDiffRatio;
p.etaDiff = rearDiffEff;
p.etaEM = 0.90;
p.Q = 3600 * Q_Ah;

%% Motor torque calibration
% Extracted from ElectricMachine1.sldd

p.omega_bp = omega_bp;
p.Tmax_bp = Tmax_bp;
p.Tmin_bp = Tmin_bp;


p.SOCbp = maps.SOC_bp;
p.OCV = maps.OCV_pack;
p.R = maps.R_pack;

%% Reference and controller gains
p.vref = 20;
p.zref = 0.60;

p.kv = 0.1;
p.kz = 0.01;
p.alpha = 100;

%% Initial conditions
v0 = 15;       % Initial speed [m/s]
z0 = 0.40;     % Initial SOC

x0 = [v0; z0];

%% Simulate nonlinear closed-loop system
tspan = [0 400];

[t,x] = ode45(@(t,x) p4rhs(t,x,p),tspan,x0);

%% Evaluate control inputs and Lyapunov function
n = length(t);
Tm = zeros(n,1);
Fe = zeros(n,1);
V = zeros(n,1);

for k = 1:n
    [~,Tm(k),Fe(k),V(k)] = p4rhs(t(k),x(k,:)',p);
end

%% Plot results
figure;

subplot(2,2,1)
plot(t,x(:,1),'LineWidth',1.5)
hold on
yline(p.vref,'--')
xlabel('Time (s)')
ylabel('Velocity (m/s)')
title('Vehicle Velocity')
grid on

subplot(2,2,2)
plot(t,100*x(:,2),'LineWidth',1.5)
hold on
yline(100*p.zref,'--')
xlabel('Time (s)')
ylabel('SOC (%)')
title('Battery SOC')
grid on

subplot(2,2,3)
plot(t,Tm,'LineWidth',1.5)
hold on
plot(t,Fe,'LineWidth',1.5)
xlabel('Time (s)')
ylabel('Control Input')
legend('Motor Torque (Nm)', ...
       'Engine Force (N)')
title('Controller Commands')
grid on

subplot(2,2,4)
plot(t,V,'LineWidth',1.5)
xlabel('Time (s)')
ylabel('Lyapunov Function')
title('Lyapunov Function Evolution')
grid on

%% Report results
fprintf('\nClosed-Loop Simulation Results:\n');
fprintf('Initial velocity: %.3f m/s\n',v0);
fprintf('Final velocity: %.3f m/s\n',x(end,1));
fprintf('Initial SOC: %.3f %%\n',100*z0);
fprintf('Final SOC: %.3f %%\n',100*x(end,2));
fprintf('Initial Lyapunov value: %.6f\n',V(1));
fprintf('Final Lyapunov value: %.6f\n',V(end));
fprintf('Maximum absolute motor torque: %.3f Nm\n', ...
    max(abs(Tm)));
fprintf('Engine force range: %.2f to %.2f N\n', ...
    min(Fe),max(Fe));

%% Nonlinear plant and controller
function [dx,Tm,Fe,V] = p4rhs(~,x,p)

v = x(1);
z = x(2);

ev = v - p.vref;
ez = z - p.zref;

% Battery open-circuit voltage and resistance
Voc = interp1(p.SOCbp,p.OCV,z,'linear');
R = interp1(p.SOCbp,p.R,z,'linear');

% Desired SOC dynamics converted to current
Icmd = p.Q * p.kz * ez;
Pcmd = Voc*Icmd - R*Icmd^2;

% Simplified motor speed
omega = p.ratio*v/p.r;

if omega <= 0
    error('Motor-speed model requires positive velocity.');
end

% Bidirectional power conversion
%% Motor torque command and saturation

if Pcmd >= 0
    Tm_requested = p.etaEM * Pcmd / omega;
else
    Tm_requested = Pcmd / (p.etaEM * omega);
end

% Motor speed-dependent torque limits
Tmax_allowed = interp1(p.omega_bp, ...
    p.Tmax_bp, omega, 'linear');

Tmin_allowed = interp1(p.omega_bp, ...
    p.Tmin_bp, omega, 'linear');

% Ensure motor speed lies within calibration range
if isnan(Tmax_allowed) || isnan(Tmin_allowed)
    error('Motor speed is outside calibrated operating range.');
end

% Apply motor torque saturation
Tm = min(max(Tm_requested, Tmin_allowed), Tmax_allowed);

% Equivalent motor wheel force
Fm = p.etaDiff*p.ratio*Tm/p.r;

% Nonlinear engine-equivalent force command
Fe = p.kd*v^2 + p.Froll ...
     - Fm - p.m*p.kv*ev;

% Actual reduced longitudinal dynamics
vdot = (Fe + Fm - p.kd*v^2 - p.Froll)/p.m;

% Reconstruct battery electrical power
Pmech = Tm*omega;

if Pmech >= 0
    Pbat = Pmech/p.etaEM;
else
    Pbat = p.etaEM*Pmech;
end

D = Voc^2 - 4*R*Pbat;

if D < 0
    error('Infeasible battery power request.');
end

Ibat = 2*Pbat/(Voc + sqrt(D));
zdot = -Ibat/p.Q;

dx = [vdot; zdot];

% Candidate Lyapunov function
V = 0.5*ev^2 + 0.5*p.alpha*ez^2;

end

%% Motor Torque Constraint Verification

% Motor speed during simulation
omega_sim = p.ratio * x(:,1) / p.r;

% Interpolate calibrated torque limits
Tmax_sim = interp1(omega_bp, Tmax_bp, omega_sim);
Tmin_sim = interp1(omega_bp, Tmin_bp, omega_sim);

% Check constraints
violations = (Tm > Tmax_sim) | (Tm < Tmin_sim);

% Calculate available torque margin
torqueMargin = min([Tmax_sim - Tm, ...
    Tm - Tmin_sim], [], 2);

fprintf('\nMotor Constraint Verification:\n');
fprintf('Number of torque violations: %d\n', sum(violations));
fprintf('Minimum torque margin: %.3f Nm\n', min(torqueMargin));

% Plot torque commands and limits
figure;
plot(t,Tm,'LineWidth',1.5)
hold on
plot(t,Tmax_sim,'--','LineWidth',1.2)
plot(t,Tmin_sim,'--','LineWidth',1.2)
xlabel('Time (s)')
ylabel('Motor Torque (Nm)')
title('Motor Torque Constraint Verification')
legend('Motor Torque','Maximum Limit','Minimum Limit')
grid on
