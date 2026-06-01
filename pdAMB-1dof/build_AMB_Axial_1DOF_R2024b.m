% build_AMB_Axial_1DOF_R2024b.m
% MATLAB/Simulink R2024b script to build a 1-DOF axial active magnetic
% bearing model for preliminary flywheel rotor simulation.

clear; clc;

model = "AMB_Axial_1DOF_R2024b";
slxFile = model + ".slx";

if bdIsLoaded(model)
    close_system(model, 0);
end

if isfile(slxFile)
    delete(slxFile);
end

%% Design parameters
% Baseline condition from the preliminary AMB sizing calculation.
m = 1200;                 % rotor mass, kg
g_const = 9.81;           % gravity, m/s^2
g0 = 1.0e-3;              % nominal axial air gap per side, m
i0 = 10;                  % bias current, A
ic_max = 9;               % control current saturation, A
F_peak = 24e3;            % target axial peak force, N
i_side_peak = i0 + ic_max;% conservative peak current on attracting side, A

% Magnetic force coefficient for F = K*i^2/gap^2.
AMB_K = F_peak * g0^2 / i_side_peak^2;
force_per_current = 4 * AMB_K * i0 / g0^2;
open_loop_current_stiffness = i0 / g0;

% Feedforward current required to balance gravity around z = 0.
ic_ff = m * g_const * g0^2 / (4 * AMB_K * i0);

% Current-loop equivalent PID controller.
% Units: Kp_i in A/m, Ki_i in A/(m*s), Kd_i in A/(m/s).
% The axial AMB has open-loop negative stiffness; Kp_i must exceed the
% equivalent current stiffness i0/g0 to make the closed-loop stiffness positive.
Kp_i = 2.5e4;
Ki_i = 1.0e5;
Kd_i = 160;
i_int_max = 2.0;          % maximum integral-current contribution, A
e_int_limit = i_int_max / Ki_i;

% Physical travel protection. This represents the usable axial control stroke
% before the backup bearing/protection region. It limits the actual simulated
% displacement instead of only clipping the force calculation input.
z_limit = 0.70 * g0;
gap_min = 0.20 * g0;

z0 = 0.10e-3;             % initial axial displacement, m
v0 = 0;                   % initial axial velocity, m/s
z_ref = 0;                % target axial center position, m
t_stop = 0.5;             % simulation time, s

assignin("base", "m", m);
assignin("base", "g_const", g_const);
assignin("base", "g0", g0);
assignin("base", "i0", i0);
assignin("base", "ic_max", ic_max);
assignin("base", "AMB_K", AMB_K);
assignin("base", "force_per_current", force_per_current);
assignin("base", "open_loop_current_stiffness", open_loop_current_stiffness);
assignin("base", "ic_ff", ic_ff);
assignin("base", "Kp_i", Kp_i);
assignin("base", "Ki_i", Ki_i);
assignin("base", "Kd_i", Kd_i);
assignin("base", "i_int_max", i_int_max);
assignin("base", "e_int_limit", e_int_limit);
assignin("base", "z_limit", z_limit);
assignin("base", "gap_min", gap_min);
assignin("base", "z0", z0);
assignin("base", "v0", v0);
assignin("base", "z_ref", z_ref);

%% Create model
new_system(model);
open_system(model);

set_param(model, ...
    "StopTime", num2str(t_stop), ...
    "Solver", "ode15s", ...
    "RelTol", "1e-4", ...
    "AbsTol", "1e-7", ...
    "MaxStep", "5e-5", ...
    "SaveOutput", "on", ...
    "ReturnWorkspaceOutputs", "on");

%% Block layout helpers
x0 = 40; y0 = 60; dx = 110; dy = 70;

add_block("simulink/Sources/Constant", model + "/z_ref", ...
    "Value", "z_ref", ...
    "Position", [x0 y0 x0+70 y0+30]);

add_block("simulink/Math Operations/Sum", model + "/Position error", ...
    "Inputs", "+-", ...
    "Position", [x0+dx y0-5 x0+dx+35 y0+35]);

add_block("simulink/Math Operations/Gain", model + "/Kp current gain", ...
    "Gain", "Kp_i", ...
    "Position", [x0+2*dx y0-10 x0+2*dx+75 y0+40]);

add_block("simulink/Continuous/Integrator", model + "/Error integral", ...
    "InitialCondition", "0", ...
    "LimitOutput", "on", ...
    "UpperSaturationLimit", "e_int_limit", ...
    "LowerSaturationLimit", "-e_int_limit", ...
    "Position", [x0+2*dx y0+45 x0+2*dx+45 y0+90]);

add_block("simulink/Math Operations/Gain", model + "/Ki current gain", ...
    "Gain", "Ki_i", ...
    "Position", [x0+2.55*dx y0+45 x0+2.55*dx+75 y0+90]);

add_block("simulink/Math Operations/Gain", model + "/Kd velocity gain", ...
    "Gain", "Kd_i", ...
    "Position", [x0+2*dx y0+dy x0+2*dx+75 y0+dy+45]);

add_block("simulink/Sources/Constant", model + "/ic_ff", ...
    "Value", "ic_ff", ...
    "Position", [x0+2*dx y0+2*dy x0+2*dx+70 y0+2*dy+30]);

add_block("simulink/Math Operations/Sum", model + "/Current command", ...
    "Inputs", "+++-", ...
    "Position", [x0+3*dx y0+30 x0+3*dx+40 y0+90]);

add_block("simulink/Discontinuities/Saturation", model + "/Current saturation", ...
    "UpperLimit", "ic_max", ...
    "LowerLimit", "-ic_max", ...
    "Position", [x0+4*dx y0+35 x0+4*dx+80 y0+85]);

add_block("simulink/Signal Routing/Mux", model + "/Mux ic z", ...
    "Inputs", "2", ...
    "Position", [x0+5*dx y0+35 x0+5*dx+35 y0+95]);

add_block("simulink/User-Defined Functions/Fcn", model + "/Axial AMB force", ...
    "Expr", "AMB_K*((i0+u(1))^2/((sqrt((g0-u(2))^2+gap_min^2))^2) - (i0-u(1))^2/((sqrt((g0+u(2))^2+gap_min^2))^2))", ...
    "Position", [x0+6*dx y0+35 x0+6*dx+150 y0+85]);

add_block("simulink/Sources/Constant", model + "/Rotor weight", ...
    "Value", "m*g_const", ...
    "Position", [x0+6*dx y0+dy+35 x0+6*dx+90 y0+dy+65]);

add_block("simulink/Math Operations/Sum", model + "/Net axial force", ...
    "Inputs", "+-", ...
    "Position", [x0+7.6*dx y0+40 x0+7.6*dx+40 y0+90]);

add_block("simulink/Math Operations/Gain", model + "/1 over m", ...
    "Gain", "1/m", ...
    "Position", [x0+8.2*dx y0+35 x0+8.2*dx+70 y0+85]);

add_block("simulink/Continuous/Integrator", model + "/Velocity zdot", ...
    "InitialCondition", "v0", ...
    "Position", [x0+9*dx y0+35 x0+9*dx+45 y0+85]);

add_block("simulink/Continuous/Integrator", model + "/Position z", ...
    "InitialCondition", "z0", ...
    "LimitOutput", "on", ...
    "UpperSaturationLimit", "z_limit", ...
    "LowerSaturationLimit", "-z_limit", ...
    "Position", [x0+9.7*dx y0+35 x0+9.7*dx+45 y0+85]);

add_block("simulink/Sinks/To Workspace", model + "/z_to_workspace", ...
    "VariableName", "z_axial", ...
    "SaveFormat", "Timeseries", ...
    "Position", [x0+10.5*dx y0-35 x0+10.5*dx+95 y0-5]);

add_block("simulink/Sinks/To Workspace", model + "/zdot_to_workspace", ...
    "VariableName", "zdot_axial", ...
    "SaveFormat", "Timeseries", ...
    "Position", [x0+10.5*dx y0+15 x0+10.5*dx+95 y0+45]);

add_block("simulink/Sinks/To Workspace", model + "/ic_to_workspace", ...
    "VariableName", "ic_control", ...
    "SaveFormat", "Timeseries", ...
    "Position", [x0+5*dx y0-45 x0+5*dx+95 y0-15]);

add_block("simulink/Sinks/To Workspace", model + "/Fm_to_workspace", ...
    "VariableName", "Fm_axial", ...
    "SaveFormat", "Timeseries", ...
    "Position", [x0+7*dx y0-45 x0+7*dx+95 y0-15]);

add_block("simulink/Sinks/Scope", model + "/Axial response scope", ...
    "Position", [x0+10.5*dx y0+85 x0+10.5*dx+135 y0+135]);

%% Connections
add_line(model, "z_ref/1", "Position error/1", "autorouting", "on");
add_line(model, "Position z/1", "Position error/2", "autorouting", "on");
add_line(model, "Position error/1", "Kp current gain/1", "autorouting", "on");
add_line(model, "Kp current gain/1", "Current command/1", "autorouting", "on");
add_line(model, "Position error/1", "Error integral/1", "autorouting", "on");
add_line(model, "Error integral/1", "Ki current gain/1", "autorouting", "on");
add_line(model, "Ki current gain/1", "Current command/2", "autorouting", "on");
add_line(model, "ic_ff/1", "Current command/3", "autorouting", "on");
add_line(model, "Velocity zdot/1", "Kd velocity gain/1", "autorouting", "on");
add_line(model, "Kd velocity gain/1", "Current command/4", "autorouting", "on");
add_line(model, "Current command/1", "Current saturation/1", "autorouting", "on");
add_line(model, "Current saturation/1", "Mux ic z/1", "autorouting", "on");
add_line(model, "Position z/1", "Mux ic z/2", "autorouting", "on");
add_line(model, "Mux ic z/1", "Axial AMB force/1", "autorouting", "on");
add_line(model, "Axial AMB force/1", "Net axial force/1", "autorouting", "on");
add_line(model, "Rotor weight/1", "Net axial force/2", "autorouting", "on");
add_line(model, "Net axial force/1", "1 over m/1", "autorouting", "on");
add_line(model, "1 over m/1", "Velocity zdot/1", "autorouting", "on");
add_line(model, "Velocity zdot/1", "Position z/1", "autorouting", "on");

add_line(model, "Position z/1", "z_to_workspace/1", "autorouting", "on");
add_line(model, "Velocity zdot/1", "zdot_to_workspace/1", "autorouting", "on");
add_line(model, "Current saturation/1", "ic_to_workspace/1", "autorouting", "on");
add_line(model, "Axial AMB force/1", "Fm_to_workspace/1", "autorouting", "on");
add_line(model, "Position z/1", "Axial response scope/1", "autorouting", "on");

%% Add model notes
annotationText = strjoin([
    "Axial 1-DOF AMB model"
    "m = " + string(round(m)) + " kg, g0 = " + string(g0*1000) + " mm, i0 = " + string(i0) + " A"
    "PID: Kp_i = " + string(Kp_i) + " A/m, Ki_i = " + string(Ki_i) + " A/(m*s), Kd_i = " + string(Kd_i) + " A/(m/s)"
    "Integral state limit = +/-" + string(e_int_limit) + " m*s, equivalent to +/-" + string(i_int_max) + " A"
    "Actual z output is limited to +/-" + string(z_limit*1000) + " mm"
    "Fm = K*((i0+ic)^2/(g0-z)^2 - (i0-ic)^2/(g0+z)^2), with regularized gap"
    "Dynamics: m*zddot = Fm - m*g"
    "This is a preliminary nonlinear sizing/simulation model."
    ], newline);
notePath = model + "/Model notes";
add_block("built-in/Note", notePath, ...
    "Text", annotationText, ...
    "Position", [70 330 620 430]);

save_system(model, slxFile);

fprintf("Created %s\\n", slxFile);
fprintf("Baseline parameters: m = %.0f kg, g0 = %.4g m, i0 = %.2f A, ic_ff = %.3f A, AMB_K = %.4g\\n", ...
    m, g0, i0, ic_ff, AMB_K);
fprintf("PID parameters: Kp_i = %.3g A/m, Ki_i = %.3g A/(m*s), Kd_i = %.3g A/(m/s)\\n", ...
    Kp_i, Ki_i, Kd_i);
fprintf("Protection parameters: z_limit = %.3g mm, integral current limit = %.3g A\\n", ...
    z_limit*1000, i_int_max);
fprintf("Linearized checks: force_per_current = %.3g N/A, open_loop_current_stiffness = %.3g A/m\\n", ...
    force_per_current, open_loop_current_stiffness);
fprintf("Run with: sim('%s')\\n", model);

%% Run one baseline simulation and plot results
simOut = sim(model);

z_axial = getSimulationSignal(simOut, "z_axial");
zdot_axial = getSimulationSignal(simOut, "zdot_axial");
ic_control = getSimulationSignal(simOut, "ic_control");
Fm_axial = getSimulationSignal(simOut, "Fm_axial");

figure("Name", "AMB axial 1DOF baseline response", "Color", "w");

subplot(4, 1, 1);
plot(z_axial.Time, squeeze(z_axial.Data) * 1000, "LineWidth", 1.2);
grid on;
yline(z_limit * 1000, "--r", "protection +");
yline(-z_limit * 1000, "--r", "protection -");
yline(0, ":k", "center");
ylabel("z / mm");
title("Axial displacement");

subplot(4, 1, 2);
plot(zdot_axial.Time, squeeze(zdot_axial.Data), "LineWidth", 1.2);
grid on;
ylabel("zdot / m/s");
title("Axial velocity");

subplot(4, 1, 3);
plot(ic_control.Time, squeeze(ic_control.Data), "LineWidth", 1.2);
grid on;
ylabel("ic / A");
title("Control current");

subplot(4, 1, 4);
plot(Fm_axial.Time, squeeze(Fm_axial.Data) / 1000, "LineWidth", 1.2);
grid on;
ylabel("Fm / kN");
xlabel("Time / s");
title("Axial magnetic force");

fprintf("Baseline simulation completed. Final z = %.6g mm, final ic = %.6g A, final Fm = %.6g N\\n", ...
    z_axial.Data(end) * 1000, ic_control.Data(end), Fm_axial.Data(end));

function sig = getSimulationSignal(simOut, varName)
    try
        sig = simOut.get(varName);
    catch
        sig = evalin("base", varName);
    end
end
