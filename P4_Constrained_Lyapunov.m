
%% ME 7673 - Constrained Lyapunov Controller
% Original and integral nonlinear controllers
% Sixth-gear engine-force saturation approximation

clearvars;
clc;
close all;

%% Load verified model parameters and constraint
D = load('P4_Integral_Results.mat');
p = D.p;

E = load('P4_Engine_Constraint_Scenario.mat');

%% Common simulation settings
tspan = 0:1:400;
xInitial = [18; 0.55];

% Standard test matches the existing 200 N disturbance.
% Stress test uses a stronger disturbance to investigate
% whether engine saturation becomes active.
caseNames = {'Standard','Stress'};
distForces = [200,1000];

controllerNames = {'Original','Integral'};
results = struct();

options = odeset('RelTol',1e-7, ...
                 'AbsTol',1e-9, ...
                 'MaxStep',1);

%% Run constrained simulations
for j = 1:numel(caseNames)

    pTest = p;
    pTest.disturbanceForce = distForces(j);

    for c = 1:numel(controllerNames)

        useIntegral = (c == 2);

        if useIntegral
            x0 = [xInitial;0];
        else
            x0 = xInitial;
        end

        [t,x] = ode45( ...
            @(t,x) modelRHS(t,x,pTest,E,useIntegral), ...
            tspan,x0,options);

        n = numel(t);

        FeCmd = zeros(n,1);
        FeAct = zeros(n,1);
        Fmax = zeros(n,1);
        Tm = zeros(n,1);
        Pbat = zeros(n,1);

        for k = 1:n

            [~,FeCmd(k),FeAct(k),Fmax(k), ...
                Tm(k),Pbat(k)] = modelRHS( ...
                t(k),x(k,:)',pTest,E,useIntegral);

        end

        saturated = abs(FeCmd-FeAct) > 1e-5;

        name = [controllerNames{c},'_',caseNames{j}];

        results.(name) = struct( ...
            't',t,'x',x, ...
            'FeCmd',FeCmd,'FeAct',FeAct, ...
            'Fmax',Fmax,'Tm',Tm,'Pbat',Pbat, ...
            'saturated',saturated);

        %% Display performance
        velRMSE = sqrt(mean((x(:,1)-pTest.vref).^2));

        fprintf('\n%s\n',name);
        fprintf('Final velocity: %.4f m/s\n',x(end,1));
        fprintf('Final SOC: %.4f %%\n',100*x(end,2));
        fprintf('Velocity RMSE: %.4f m/s\n',velRMSE);
        fprintf('Maximum requested force: %.2f N\n', ...
            max(FeCmd));
        fprintf('Maximum applied force: %.2f N\n', ...
            max(FeAct));
        fprintf('Saturated samples: %d / %d\n', ...
            sum(saturated),n);

    end
end

%% Figure 1 - Standard velocity comparison
A = results.Original_Standard;
B = results.Integral_Standard;

figStandard = figure;

plot(A.t,A.x(:,1),'LineWidth',1.5);
hold on;
plot(B.t,B.x(:,1),'LineWidth',1.5);
yline(p.vref,'--');

xlabel('Time (s)');
ylabel('Vehicle Velocity (m/s)');
title('Standard Disturbance - Constrained Controllers');
legend('Original','Integral','Reference', ...
       'Location','best');
grid on;

%% Figure 2 - Stress velocity comparison
A = results.Original_Stress;
B = results.Integral_Stress;

figStress = figure;

plot(A.t,A.x(:,1),'LineWidth',1.5);
hold on;
plot(B.t,B.x(:,1),'LineWidth',1.5);
yline(p.vref,'--');

xlabel('Time (s)');
ylabel('Vehicle Velocity (m/s)');
title('Stress Disturbance - Constrained Controllers');
legend('Original','Integral','Reference', ...
       'Location','best');
grid on;

%% Figure 3 - Integral controller engine constraint
B = results.Integral_Stress;

figForce = figure;

plot(B.t,B.FeCmd,'LineWidth',1.5);
hold on;
plot(B.t,B.FeAct,'LineWidth',1.5);
plot(B.t,B.Fmax,'--','LineWidth',1.5);

xlabel('Time (s)');
ylabel('Engine-Equivalent Wheel Force (N)');
title('Integral Controller - Engine Force Saturation');
legend('Requested','Applied','Upper Limit', ...
       'Location','best');
grid on;

%% Save everything
save('P4_Constrained_Results.mat','results');

disp('Constrained simulations saved successfully.');

%% Final Performance and Lyapunov Summary

names = {'Original_Standard', ...
    'Integral_Standard', ...
    'Original_Stress', ...
    'Integral_Stress'};

RMSE = zeros(4,1);
FinalSOC = zeros(4,1);
MaxForce = zeros(4,1);
SatSamples = zeros(4,1);

for k = 1:4
    R = results.(names{k});

    ev = R.x(:,1)-p.vref;

    RMSE(k) = sqrt(mean(ev.^2));
    FinalSOC(k) = 100*R.x(end,2);
    MaxForce(k) = max(R.FeAct);
    SatSamples(k) = sum(R.saturated);
end

summaryTable = table( ...
    string(names(:)),RMSE,FinalSOC, ...
    MaxForce,SatSamples, ...
    'VariableNames', ...
    {'Controller','RMSE','FinalSOC', ...
    'MaxEngineForce','SaturatedSamples'});

fprintf('\n===== FINAL PERFORMANCE SUMMARY =====\n');
disp(summaryTable);

fprintf('Standard RMSE reduction: %.2f %%\n', ...
    100*(RMSE(1)-RMSE(2))/RMSE(1));

fprintf('Stress RMSE reduction: %.2f %%\n', ...
    100*(RMSE(3)-RMSE(4))/RMSE(3));

%% Lyapunov derivative - original controller
A = results.Original_Standard;

evA = A.x(:,1)-p.vref;
ezA = A.x(:,2)-p.zref;

FdA = zeros(size(A.t));
FdA(A.t>=p.disturbanceStart & ...
    A.t<p.disturbanceEnd) = 200;

deltaFA = A.FeAct-A.FeCmd;

VdotOriginal = -p.kv*evA.^2 ...
    - p.alpha*p.kz*ezA.^2 ...
    + evA.*(deltaFA-FdA)/p.m;

%% Augmented Lyapunov derivative - integral controller
B = results.Integral_Standard;

evB = B.x(:,1)-p.vref;
ezB = B.x(:,2)-p.zref;

deltaFB = B.FeAct-B.FeCmd;

VdotIntegral = -p.kv*evB.^2 ...
    - p.alpha*p.kz*ezB.^2 ...
    + evB.*deltaFB/p.m;

fprintf('\n===== LYAPUNOV DERIVATIVE SUMMARY =====\n');

fprintf('Original positive derivative samples: %d\n', ...
    sum(VdotOriginal>1e-9));

fprintf('Integral positive derivative samples: %d\n', ...
    sum(VdotIntegral>1e-9));

fprintf('Integral maximum derivative: %.6f\n', ...
    max(VdotIntegral));

% Expressions assume ideal SOC error dynamics.
% Integral expression applies between disturbance switches.
% Switching equilibrium changes require separate interpretation.

save('P4_Final_Summary.mat', ...
    'summaryTable','VdotOriginal','VdotIntegral');


%% Publish all seven principal figures to figures/
% The analyses below use stored simulation trajectories.
% Derivative formulas assume ideal SOC regulation and apply
% between disturbance switching events.
A = results.Original_Standard;
B = results.Integral_Standard;

evA = A.x(:,1)-p.vref;
ezA = A.x(:,2)-p.zref;
Voriginal = 0.5*evA.^2 + 0.5*p.alpha*ezA.^2;

FdB = zeros(size(B.t));
FdB(B.t >= p.disturbanceStart & ...
    B.t < p.disturbanceEnd) = p.disturbanceForce;
xiStar = -FdB/(p.m*p.ki);
evB = B.x(:,1)-p.vref;
ezB = B.x(:,2)-p.zref;
Vaugmented = 0.5*evB.^2 + ...
    0.5*p.ki*(B.x(:,3)-xiStar).^2 + ...
    0.5*p.alpha*ezB.^2;

figOriginalV = figure;
plot(A.t,Voriginal,'LineWidth',1.5);
xlabel('Time (s)'); ylabel('V');
title('Original Controller - Lyapunov Candidate'); grid on;

figOriginalDot = figure;
plot(A.t,VdotOriginal,'LineWidth',1.5); hold on; yline(0,'--');
xlabel('Time (s)'); ylabel('Analytical dV/dt');
title('Original Controller - Lyapunov Derivative'); grid on;

figIntegralV = figure;
plot(B.t,Vaugmented,'LineWidth',1.5);
xlabel('Time (s)'); ylabel('V_a');
title('Integral Controller - Augmented Lyapunov Candidate'); grid on;

figIntegralDot = figure;
plot(B.t,VdotIntegral,'LineWidth',1.5); hold on; yline(0,'--');
xlabel('Time (s)'); ylabel('Analytical dV_a/dt');
title('Integral Controller - Piecewise Lyapunov Derivative'); grid on;

if ~isfolder('figures')
    mkdir('figures');
end

allFigs = {figStandard,figStress,figForce, ...
    figOriginalV,figOriginalDot,figIntegralV,figIntegralDot};
allFiles = {'standard_velocity.png','stress_velocity.png', ...
    'engine_force_stress.png','original_lyapunov.png', ...
    'original_lyapunov_derivative.png', ...
    'integral_augmented_lyapunov.png', ...
    'integral_lyapunov_derivative.png'};

for kk = 1:numel(allFigs)
    exportgraphics(allFigs{kk},fullfile('figures',allFiles{kk}), ...
        'Resolution',300);
end

fprintf('Exported %d figures to figures/\n',numel(allFigs));

%% ========================================================
% Local nonlinear dynamics
% =========================================================
function [dx,FeCmd,FeAct,Fmax,Tm,Pbat] = ...
    modelRHS(t,x,p,E,useIntegral)

v = x(1);
z = x(2);

xi = 0;
if useIntegral
    xi = x(3);
end

ev = v-p.vref;
ez = z-p.zref;

%% Battery calibration
Voc = interp1(p.SOCbp,p.OCV,z,'linear',NaN);
R = interp1(p.SOCbp,p.R,z,'linear',NaN);

if ~isfinite(Voc) || ~isfinite(R)
    error('Battery SOC outside calibration range.');
end

Icmd = p.Q*p.kz*ez;
Pcmd = Voc*Icmd-R*Icmd^2;

%% Motor torque command and limit
omega = p.ratio*v/p.r;

if omega <= 0
    error('Motor speed must remain positive.');
end

if Pcmd >= 0
    Trequested = p.etaEM*Pcmd/omega;
else
    Trequested = Pcmd/(p.etaEM*omega);
end

Tmax = interp1(p.omega_bp,p.Tmax_bp, ...
               omega,'linear',NaN);
Tmin = interp1(p.omega_bp,p.Tmin_bp, ...
               omega,'linear',NaN);

if ~isfinite(Tmax) || ~isfinite(Tmin)
    error('Motor speed outside calibration range.');
end

Tm = min(max(Trequested,Tmin),Tmax);

Fm = p.etaDiff*p.ratio*Tm/p.r;

%% Lyapunov engine-force request
FeCmd = p.kd*v^2+p.Froll-Fm-p.m*p.kv*ev;

if useIntegral
    FeCmd = FeCmd-p.m*p.ki*xi;
end

%% Sixth-gear engine-force constraint
Fmax = interp1(E.v,E.Fmax,v,'linear',NaN);

if ~isfinite(Fmax)
    error(['Engine constraint speed range exceeded. ', ...
           'Review the simulated vehicle speed.']);
end

% Assumed nonnegative engine propulsion force
FeAct = min(max(FeCmd,0),Fmax);

%% Identical external disturbance for both controllers
Fdist = 0;

if t >= p.disturbanceStart && t < p.disturbanceEnd
    Fdist = p.disturbanceForce;
end

vdot = (FeAct+Fm-p.kd*v^2-p.Froll-Fdist)/p.m;

%% Actual electrical power and battery dynamics
Pmech = Tm*omega;

if Pmech >= 0
    Pbat = Pmech/p.etaEM;
else
    Pbat = p.etaEM*Pmech;
end

D = Voc^2-4*R*Pbat;

if D < 0 || ~isfinite(D)
    error('Battery electrical power is infeasible.');
end

Ibat = 2*Pbat/(Voc+sqrt(D));
zdot = -Ibat/p.Q;

if useIntegral
    dx = [vdot;zdot;ev];
else
    dx = [vdot;zdot];
end

end
