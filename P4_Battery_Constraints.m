
%% ME 7673 - P4 HEV Battery Constraints
% Advanced Mechanical System Control
%
% Purpose:
% Examine SOC-dependent battery charging and
% discharging power-limit scaling.
%
% Parameters recorded from the MathWorks P4
% hybrid-electric vehicle controller study.
%
% This script:
% - Defines SOC-dependent scaling factors
% - Plots charging and discharging power limits
% - Identifies the selected SOC operating range
% - Saves calibration data for later analysis
%
% Important:
% This script does not enforce battery power,
% current, or SOC constraints during a simulation.
% The stored battery constraints are exploratory
% and are not directly applied in the final
% four-case Lyapunov controller comparison.
%
% Final controller comparison:
% P4_Constrained_Lyapunov.m


clearvars;
clc;

%% SOC breakpoints
SOC_bp = 0:0.1:1;

%% SOC-dependent constraint scaling
chargeFactor = ...
    [1 1 1 1 1 1 1 0.9 0.7 0.5 0];

dischargeFactor = ...
    [0 0.5 0.7 0.9 1 1 1 1 1 1 1];

%% ECMS battery operating limits
BattCurrMax = 150;             % A
BattChrgPwrMax = -30000;       % W
BattDischrgPwrMax = 46000;     % W

SOCmin = 0.40;
SOCtarget = 0.60;
SOCmax = 0.80;

%% Plot charging/discharging power limits
SOCplot = linspace(0,1,501);

chargeScaling = interp1( ...
    SOC_bp,chargeFactor,SOCplot,'linear');

dischargeScaling = interp1( ...
    SOC_bp,dischargeFactor,SOCplot,'linear');

PchargeLimit = BattChrgPwrMax.*chargeScaling;
PdischargeLimit = BattDischrgPwrMax.*dischargeScaling;

figure;

plot(100*SOCplot,PchargeLimit/1000, ...
    'LineWidth',1.5)
hold on

plot(100*SOCplot,PdischargeLimit/1000, ...
    'LineWidth',1.5)

xline(100*SOCmin,'--','Minimum SOC')
xline(100*SOCmax,'--','Maximum SOC')

xlabel('Battery SOC (%)')
ylabel('Battery Power Limit (kW)')
title('P4 HEV SOC-Dependent Battery Power Constraints')
legend('Charging Limit','Discharging Limit', ...
    'Location','best')
grid on

%% Save constraint calibration
save('P4_Battery_Constraints.mat', ...
    'SOC_bp','chargeFactor','dischargeFactor', ...
    'BattCurrMax','BattChrgPwrMax', ...
    'BattDischrgPwrMax', ...
    'SOCmin','SOCtarget','SOCmax');

disp('P4 battery constraint calibration saved successfully.')
