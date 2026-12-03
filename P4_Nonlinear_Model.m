%% ME 7673 - Nonlinear Vehicle Model
% Advanced Mechanical System Control
%
% Purpose:
% Develop and examine the reduced-order nonlinear
% P4 hybrid electric vehicle model.
%
% Physical states:
% x1 = Vehicle velocity [m/s]
% x2 = Battery state of charge [fraction]
%
% This script evaluates:
% - Longitudinal vehicle dynamics
% - Nonlinear battery and motor relationships
% - Nominal equilibrium conditions
% - Open-loop local stability
% - Lyapunov candidate and derivative surfaces
% - Preliminary controller feasibility
%
% Supporting analysis only.
% Final controller comparison:
% P4_Constrained_Lyapunov.m

%% Load baseline parameters
P4_Baseline_Parameters

%% Aerodynamic parameters
rho = 1.225;  % Assumed air density [kg/m^3]

% Aerodynamic drag coefficient
k_drag = 0.5 * rho * Cd * Af;

fprintf('Aerodynamic drag coefficient: %.5f N/(m/s)^2\n', ...
    k_drag);
%% Rolling Resistance
% Simplified constant rolling resistance for forward motion

Crr = 0.01;          % Assumed rolling resistance coefficient

F_roll = Crr * m * g;

fprintf('Rolling resistance force: %.2f N\n', F_roll);

%% Longitudinal Dynamics
% Level road, no wind, positive vehicle velocity
%
% m*dv/dt = F_traction - k_drag*v^2 - F_roll

% Example operating point (illustrative, not a simulation)
v_test = 20;         % Vehicle speed [m/s]

F_drag = k_drag * v_test^2;

% Required traction force for constant speed
F_traction_eq = F_drag + F_roll;

fprintf('Aerodynamic drag at 20 m/s: %.2f N\n', F_drag);
fprintf('Equilibrium traction force: %.2f N\n', ...
    F_traction_eq);
%% Battery SOC Dynamics
% State 2: Battery state of charge
% Positive battery current represents discharge.

Q_coulombs = Q_Ah * 3600;

% Example battery discharge current
I_bat_test = 10;       % Battery current [A]

% SOC time derivative
SOC_dot = -I_bat_test / Q_coulombs;

% Illustrative discharge duration
dt = 60;               % Time interval [s]

% SOC after 60 seconds at constant current
SOC_new = SOC0 + SOC_dot * dt;

fprintf('\nBattery SOC Dynamics:\n');
fprintf('Battery capacity: %.0f Coulombs\n', Q_coulombs);
fprintf('SOC derivative: %.8f 1/s\n', SOC_dot);
fprintf('Initial SOC: %.2f %%\n', SOC0 * 100);
fprintf('SOC after 60 seconds: %.2f %%\n', SOC_new * 100);
%% Nonlinear Battery Power-Current Relationship
% Use the battery maps extracted from the P4 reference model.

batteryMaps = load('P4_Battery_Maps.mat');

% Example operating condition
z_test = SOC0;          % Battery SOC [fraction]
P_bat_test = 5000;      % Battery power demand [W]

% Interpolate battery properties at current SOC
Voc = interp1(batteryMaps.SOC_bp, ...
    batteryMaps.OCV_pack, z_test, 'linear');

Rint = interp1(batteryMaps.SOC_bp, ...
    batteryMaps.R_pack, z_test, 'linear');

% Verify physically admissible power
discriminant = Voc^2 - 4*Rint*P_bat_test;

if Voc <= 0 || Rint <= 0 || discriminant < 0
    error('Invalid battery operating point.');
end

% Calculate battery discharge current
I_bat = 2*P_bat_test / (Voc + sqrt(discriminant));

% Calculate corresponding SOC derivative
z_dot = -I_bat / (3600*Q_Ah);

% Verify electrical power balance
P_check = Voc*I_bat - Rint*I_bat^2;

fprintf('\nNonlinear Battery Test:\n');
fprintf('Battery OCV: %.3f V\n', Voc);
fprintf('Battery resistance: %.5f Ohm\n', Rint);
fprintf('Battery current: %.3f A\n', I_bat);
fprintf('SOC derivative: %.8f 1/s\n', z_dot);
fprintf('Calculated battery power: %.2f W\n', P_check);

%% Motor Torque to Battery Power Coupling
% Simplified P4 motor operation during positive propulsion.
% Assumes no wheel slip and no accessory electrical load.

% Assumed motor efficiency for initial reduced model
eta_EM = 0.90;

% Illustrative operating condition
v_motor_test = 20;       % Vehicle speed [m/s]
T_motor_test = 50;       % Electric motor torque [Nm]

% Rear differential parameters loaded from baseline script
i_motor = rearDiffRatio;
eta_diff = rearDiffEff;

% Motor angular speed [rad/s]
omega_motor = i_motor * v_motor_test / r_w;

% Motor mechanical power [W]
P_motor_mech = T_motor_test * omega_motor;

% Battery electrical power [W]
P_motor_elec = P_motor_mech / eta_EM;

% Battery current using SOC-dependent OCV and resistance
Voc_motor = interp1(batteryMaps.SOC_bp, ...
    batteryMaps.OCV_pack, SOC0, 'linear');

R_motor = interp1(batteryMaps.SOC_bp, ...
    batteryMaps.R_pack, SOC0, 'linear');

D_motor = Voc_motor^2 - 4*R_motor*P_motor_elec;

if D_motor < 0
    error('Battery power demand exceeds the simplified model limit.');
end

I_motor = 2*P_motor_elec / ...
    (Voc_motor + sqrt(D_motor));

SOC_dot_motor = -I_motor / (3600*Q_Ah);

% Approximate motor traction force
F_motor = eta_diff * i_motor * T_motor_test / r_w;

fprintf('\nMotor-Battery Coupling Test:\n');
fprintf('Motor speed: %.2f rad/s\n', omega_motor);
fprintf('Motor mechanical power: %.2f W\n', P_motor_mech);
fprintf('Motor electrical power: %.2f W\n', P_motor_elec);
fprintf('Motor traction force: %.2f N\n', F_motor);
fprintf('Battery current: %.3f A\n', I_motor);
fprintf('SOC derivative: %.8f 1/s\n', SOC_dot_motor);

%% Candidate Equilibrium Verification
% Steady forward velocity and constant battery SOC
% Simplified level-road, zero-accessory-load model

v_eq = 20;           % Desired vehicle speed [m/s]
z_eq = 0.60;         % Desired battery SOC
Tm_eq = 0;           % Motor torque [Nm]

% Road-load resistance
F_drag_eq = k_drag * v_eq^2;
F_res_eq = F_drag_eq + F_roll;

% Engine equivalent traction force
Fe_eq = F_res_eq;

% Motor contribution to traction
Fm_eq = eta_diff * i_motor * Tm_eq / r_w;

% Longitudinal state derivative
v_dot_eq = (Fe_eq + Fm_eq - F_res_eq) / m;

% Battery power and current
P_bat_eq = 0;
I_bat_eq = 0;

% SOC state derivative
z_dot_eq = -I_bat_eq / (3600 * Q_Ah);

fprintf('\nCandidate Equilibrium Verification:\n');
fprintf('Equilibrium velocity: %.2f m/s\n', v_eq);
fprintf('Equilibrium SOC: %.2f %%\n', z_eq * 100);
fprintf('Required engine traction force: %.2f N\n', Fe_eq);
fprintf('Equilibrium motor torque: %.2f Nm\n', Tm_eq);
fprintf('Velocity derivative: %.8f m/s^2\n', v_dot_eq);
fprintf('SOC derivative: %.8f 1/s\n', z_dot_eq);

%% Open-Loop Stability Analysis
% Linearization around v = 20 m/s and SOC = 0.60

A = [-2*k_drag*v_eq/m, 0;
    0,                0];

% Calculate eigenvalues
lambda = eig(A);

fprintf('\nOpen-Loop Stability Analysis:\n');

disp('Jacobian Matrix A:')
disp(A)

disp('Eigenvalues:')
disp(lambda)

%% Candidate Lyapunov Function
% State errors relative to the selected equilibrium

v_ref = 20;        % Reference velocity [m/s]
z_ref = 0.60;      % Reference SOC [fraction]

% Example Lyapunov weighting
alpha = 100;       % Illustrative weighting

% State error ranges
e_v = linspace(-10,10,100);
e_z = linspace(-0.10,0.10,100);

[EV,EZ] = meshgrid(e_v,e_z);

% Candidate Lyapunov function
V = 0.5*EV.^2 + 0.5*alpha*EZ.^2;

% Plot Lyapunov surface
figure;
surf(EV,EZ,V)
xlabel('Velocity Error (m/s)')
ylabel('SOC Error')
zlabel('V(e_v,e_z)')
title('Candidate Lyapunov Function')
grid on
shading interp

% Verify basic properties numerically
fprintf('\nLyapunov Candidate Verification:\n');
fprintf('V at equilibrium: %.6f\n', 0);
fprintf('Minimum sampled V: %.6f\n', min(V(:)));
fprintf('Maximum sampled V: %.6f\n', max(V(:)));

%% Open-Loop Lyapunov Derivative
% Constant engine-equivalent traction force
% Zero electric motor torque

% State error grid from previous section
% EV = velocity error
% EZ = SOC error

% Actual vehicle velocity
V_actual = v_ref + EV;

% Open-loop vehicle acceleration
Vdot_open = (Fe_eq - ...
    k_drag*V_actual.^2 - F_roll) / m;

% Battery SOC derivative at zero net battery power
Zdot_open = zeros(size(EZ));

% Lyapunov derivative
Vdot_Lyap = EV .* Vdot_open + ...
    alpha * EZ .* Zdot_open;

%% Plot Lyapunov derivative
figure;
surf(EV,EZ,Vdot_Lyap)

xlabel('Velocity Error (m/s)')
ylabel('SOC Error')
zlabel('dV/dt')
title('Open-Loop Lyapunov Derivative')
grid on
shading interp

fprintf('\nOpen-Loop Lyapunov Derivative:\n');
fprintf('Maximum sampled Vdot: %.8f\n', ...
    max(Vdot_Lyap(:)));
fprintf('Minimum sampled Vdot: %.8f\n', ...
    min(Vdot_Lyap(:)));

%% Desired Closed-Loop Lyapunov Derivative
% Preliminary target error dynamics
% This section does not implement a physical controller yet.

kv = 0.1;      % Candidate velocity gain [1/s]
kz = 0.01;     % Candidate SOC gain [1/s]

% Desired error dynamics
EVdot_des = -kv * EV;
EZdot_des = -kz * EZ;

% Desired Lyapunov derivative
Vdot_des = EV .* EVdot_des + ...
    alpha * EZ .* EZdot_des;

%% Plot desired closed-loop derivative
figure;
surf(EV,EZ,Vdot_des)

xlabel('Velocity Error (m/s)')
ylabel('SOC Error')
zlabel('dV/dt')
title('Desired Closed-Loop Lyapunov Derivative')
grid on
shading interp

fprintf('\nDesired Closed-Loop Lyapunov Derivative:\n');
fprintf('Maximum sampled Vdot: %.8f\n', max(Vdot_des(:)));
fprintf('Minimum sampled Vdot: %.8f\n', min(Vdot_des(:)));

%% Preliminary Nonlinear Controller Feasibility Test
% Tests an SOC value above the reference at constant speed.
% No actuator saturation is applied yet.

v_ctrl = 20;
z_ctrl = 0.65;

kv = 0.1;
kz = 0.01;
eta_EM = 0.90;

% State errors
ev_ctrl = v_ctrl - v_ref;
ez_ctrl = z_ctrl - z_ref;

% Required battery current
I_cmd = 3600 * Q_Ah * kz * ez_ctrl;

% SOC-dependent battery properties
Voc_ctrl = interp1(batteryMaps.SOC_bp, ...
    batteryMaps.OCV_pack, z_ctrl);

R_ctrl = interp1(batteryMaps.SOC_bp, ...
    batteryMaps.R_pack, z_ctrl);

% Required battery terminal power
P_cmd = Voc_ctrl*I_cmd - R_ctrl*I_cmd^2;

% Provisional motor speed
omega_ctrl = rearDiffRatio*v_ctrl/r_w;

% Motor torque corresponding to positive electrical power
if P_cmd >= 0
    Tm_cmd = eta_EM*P_cmd/omega_ctrl;
else
    Tm_cmd = P_cmd/(eta_EM*omega_ctrl);
end

% Equivalent motor traction force
am = rearDiffEff*rearDiffRatio/r_w;
Fm_cmd = am*Tm_cmd;

% Engine-equivalent traction force
Fe_cmd = k_drag*v_ctrl^2 + F_roll ...
    - Fm_cmd - m*kv*ev_ctrl;

fprintf('\nController Feasibility Test:\n');
fprintf('Velocity error: %.3f m/s\n', ev_ctrl);
fprintf('SOC error: %.3f\n', ez_ctrl);
fprintf('Battery current command: %.3f A\n', I_cmd);
fprintf('Battery power command: %.2f W\n', P_cmd);
fprintf('Motor torque command: %.3f Nm\n', Tm_cmd);
fprintf('Engine-equivalent force: %.2f N\n', Fe_cmd);


%% Controller Feasibility Across SOC Conditions
% Tests discharge, equilibrium, and charging operation.

SOC_tests = [0.55 0.60 0.65];

fprintf('\nSOC Controller Operating Point Tests:\n');
fprintf('SOC(%%)   Current(A)   Power(W)   MotorTrq(Nm)   EngineForce(N)\n');

for k = 1:length(SOC_tests)

    z = SOC_tests(k);

    % SOC error
    ez = z - z_ref;

    % Desired battery current
    Icmd = 3600 * Q_Ah * kz * ez;

    % Battery properties
    Voc = interp1(batteryMaps.SOC_bp, ...
        batteryMaps.OCV_pack, z);

    Rint = interp1(batteryMaps.SOC_bp, ...
        batteryMaps.R_pack, z);

    % Electrical battery power
    Pcmd = Voc*Icmd - Rint*Icmd^2;

    % Motor speed at 20 m/s
    omega = rearDiffRatio * v_ref / r_w;

    % Bidirectional motor conversion
    if Pcmd >= 0
        Tcmd = eta_EM * Pcmd / omega;
    else
        Tcmd = Pcmd / (eta_EM * omega);
    end

    % Approximate motor traction
    Fm = rearDiffEff * rearDiffRatio * Tcmd / r_w;

    % Engine-equivalent traction force
    Fe = k_drag*v_ref^2 + F_roll - Fm;

    fprintf('%6.1f %12.3f %11.2f %14.3f %16.2f\n', ...
        100*z, Icmd, Pcmd, Tcmd, Fe);

end
