

%% ME 7673 - Integral Lyapunov Controller
% Advanced Mechanical System Control
%
% Purpose:
% Develop and evaluate an integral-augmented nonlinear
% controller for velocity and battery SOC regulation.
%
% Initial conditions:
% Velocity = 18 m/s
% SOC = 55%
% Integral state = 0
%
% A 200 N resistance disturbance is applied from
% t = 100 s to t = 200 s.
%
% Motor torque is constrained using the calibrated
% torque-speed envelope.
%
% No sixth-gear engine-force saturation is included
% in this preliminary controller simulation.
%
% This script saves P4_Integral_Results.mat, including
% the parameter structure used by the final comparison.
%
% Final comparison: P4_Constrained_Lyapunov.m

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
%% Integral Controller Parameters
p.ki = 0.01;     % Integral velocity gain [1/s^2]

%% Disturbance Test Parameters
p.disturbanceForce = 200;   % Additional resistance [N]
p.disturbanceStart = 100;   % Start time [s]
p.disturbanceEnd = 200;     % End time [s]

%% Initial Conditions
v0 = 18;
z0 = 0.55;
xi0 = 0;

x0 = [v0; z0; xi0];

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

%% Disturbance Response Analysis

% Identify disturbance interval
disturbanceIdx = ...
    (t >= p.disturbanceStart) & ...
    (t <= p.disturbanceEnd);

% Vehicle speed during disturbance
v_dist = x(disturbanceIdx,1);

% Calculate speed deviation
minVelocity = min(v_dist);
maxVelocityError = max(abs(v_dist - p.vref));


% Theoretical steady state with integral action
% Assumes constant disturbance and feasible inputs
v_ss_integral = p.vref;
xi_ss_integral = -p.disturbanceForce/(p.m*p.ki);

fprintf('\nDisturbance Response Analysis:\n');
fprintf('Minimum velocity during disturbance: %.4f m/s\n', ...
    minVelocity);
fprintf('Maximum velocity error during disturbance: %.4f m/s\n', ...
    maxVelocityError);
fprintf('Theoretical integral steady-state velocity: %.4f m/s\n', ...
    v_ss_integral);
fprintf('Theoretical shifted integral state: %.4f m\n', ...
    xi_ss_integral);


%% Disturbance Velocity Plot

figure;

plot(t,x(:,1),'LineWidth',1.5)
hold on
yline(p.vref,'--','Reference Velocity');


xline(p.disturbanceStart,'--','Disturbance ON');
xline(p.disturbanceEnd,'--','Disturbance OFF');

xlabel('Time (s)')
ylabel('Vehicle Velocity (m/s)')
title('Vehicle Velocity Response to External Disturbance')
grid on

%% Integral Controller Performance Metrics

ev = x(:,1) - p.vref;
ez = x(:,2) - p.zref;

% Disturbance interval
idx = t >= 100 & t < 200;

% Late-disturbance interval
idxLate = t >= 180 & t < 200;

% Performance calculations
velocityRMSE = sqrt(mean(ev(idx).^2));
maxVelocityError = max(abs(ev(idx)));
lateVelocityError = mean(abs(ev(idxLate)));
finalSOCError = 100*abs(ez(end));

fprintf('\nIntegral Controller Performance Metrics:\n');
fprintf('Velocity RMSE during disturbance: %.4f m/s\n', ...
    velocityRMSE);
fprintf('Maximum velocity error during disturbance: %.4f m/s\n', ...
    maxVelocityError);
fprintf('Mean absolute velocity error (180-200 s): %.4f m/s\n', ...
    lateVelocityError);
fprintf('Final SOC error: %.4f percentage points\n', ...
    finalSOCError);
fprintf('Maximum motor torque magnitude: %.3f Nm\n', ...
    max(abs(Tm)));
fprintf('Maximum engine-equivalent force: %.2f N\n', ...
    max(Fe));


%% Plot velocity and integral state

figure;

subplot(2,1,1)
plot(t,x(:,1),'LineWidth',1.5)
hold on
yline(p.vref,'--','Reference')
xline(p.disturbanceStart,'--','Disturbance ON')
xline(p.disturbanceEnd,'--','Disturbance OFF')
xlabel('Time (s)')
ylabel('Velocity (m/s)')
title('Integral Controller - Disturbance Response')
grid on

subplot(2,1,2)
plot(t,x(:,3),'LineWidth',1.5)
xlabel('Time (s)')
ylabel('Integral Error (m)')
title('Integral Controller State')
grid on
%% Augmented Lyapunov Function Analysis
% Shifted integral state accounts for constant disturbance.

Fd = zeros(size(t));

Fd(t >= p.disturbanceStart & ...
    t < p.disturbanceEnd) = p.disturbanceForce;

% State errors
ev = x(:,1) - p.vref;
ez = x(:,2) - p.zref;

% Shifted integral state
xi_tilde = x(:,3) + Fd/(p.m*p.ki);

% Augmented Lyapunov function
Va = 0.5*ev.^2 ...
    + 0.5*p.ki*xi_tilde.^2 ...
    + 0.5*p.alpha*ez.^2;

figure;
plot(t,Va,'LineWidth',1.5)
hold on
xline(p.disturbanceStart,'--','Disturbance ON')
xline(p.disturbanceEnd,'--','Disturbance OFF')

xlabel('Time (s)')
ylabel('Augmented Lyapunov Function')
title('Augmented Lyapunov Function During Disturbance')
grid on

fprintf('\nAugmented Lyapunov Results:\n');
fprintf('Initial augmented Lyapunov value: %.6f\n',Va(1));
fprintf('Final augmented Lyapunov value: %.6f\n',Va(end));

%% Integral Controller Performance Metrics

% Velocity tracking error
ev = x(:,1) - p.vref;

% SOC tracking error
ez = x(:,2) - p.zref;

% Disturbance interval
idx = (t >= p.disturbanceStart) & ...
    (t < p.disturbanceEnd);

% RMS velocity error during disturbance
RMSE_velocity = sqrt(mean(ev(idx).^2));

% Maximum absolute velocity error during disturbance
Max_velocity_error = max(abs(ev(idx)));

% Mean absolute velocity error near disturbance end
steadyIdx = (t >= 180) & (t < 200);
steady_error = mean(abs(ev(steadyIdx)));

% SOC final error
SOC_final_error = 100 * abs(ez(end));

% Engine force and motor torque
max_motor_torque = max(abs(Tm));
max_engine_force = max(Fe);

fprintf('\nIntegral Controller Performance Metrics:\n');
fprintf('Velocity RMSE during disturbance: %.4f m/s\n', RMSE_velocity);
fprintf('Maximum velocity error during disturbance: %.4f m/s\n', Max_velocity_error);
fprintf('Mean absolute velocity error (180-200 s): %.4f m/s\n', steady_error);
fprintf('Final SOC error: %.4f percentage points\n', SOC_final_error);
fprintf('Maximum motor torque magnitude: %.3f Nm\n', max_motor_torque);
fprintf('Maximum engine-equivalent force: %.2f N\n', max_engine_force);

%% Save Integral Controller Results

save('P4_Integral_Results.mat', ...
    't', 'x', 'Tm', 'Fe', 'p');

disp('Integral controller results saved.')


%% Nonlinear plant and controller
function [dx,Tm,Fe,V] = p4rhs(t,x,p)

v = x(1);
z = x(2);
xi = x(3);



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
%% Integral-Augmented Engine Force Command
Fe = p.kd*v^2 + p.Froll ...
    - Fm ...
    - p.m*p.kv*ev ...
    - p.m*p.ki*xi;
% Actual reduced longitudinal dynamics
% External longitudinal resistance disturbance
Fdist = 0;

if t >= p.disturbanceStart && t < p.disturbanceEnd
    Fdist = p.disturbanceForce;
end

% Actual vehicle acceleration with disturbance
vdot = (Fe + Fm - p.kd*v^2 - p.Froll - Fdist)/p.m;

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

%% Integral State Dynamics
xidot = ev;

% Augmented nonlinear state derivatives
dx = [vdot; zdot; xidot];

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
