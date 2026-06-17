% build_AMB_Axial_1DOF_PID_RLCoil_VLimit_R2024b.m
% MATLAB/Simulink R2024b script to build a 1-DOF axial active magnetic
% bearing model with:
% 1) outer axial PID position controller,
% 2) inner PI current loop,
% 3) coil R-L dynamics,
% 4) power amplifier voltage saturation.

clear; clc;

model = "AMB_Axial_1DOF_PID_RLCoil_VLimit_R2024b";
slxFile = model + ".slx";

if bdIsLoaded(model)
    close_system(model, 0);
end

if isfile(slxFile)
    delete(slxFile);
end

%% Design parameters
m = 1200;                 % rotor mass, kg
g_const = 9.81;           % gravity, m/s^2
g0 = 1.0e-3;              % nominal axial air gap per side, m
i0 = 10;                  % bias current, A
ic_max = 9;               % outer-loop control current reference saturation, A
F_peak = 24e3;            % target axial peak force, N
i_side_peak = i0 + ic_max;% conservative peak current on attracting side, A

% Magnetic force coefficient for F = K*i^2/gap^2.
AMB_K = F_peak * g0^2 / i_side_peak^2;
force_per_current = 4 * AMB_K * i0 / g0^2;
open_loop_current_stiffness = i0 / g0;

% Feedforward current required to balance gravity around z = 0.
ic_ff = m * g_const * g0^2 / (4 * AMB_K * i0);

% Outer axial PID position controller.
% Units: Kp_i in A/m, Ki_i in A/(m*s), Kd_i in A/(m/s).
Kp_i = 2.5e4;
Ki_i = 1.0e5;
Kd_i = 160;
i_int_max = 2.0;          % maximum outer integral-current contribution, A
e_int_limit = i_int_max / Ki_i;

% Inner current PI controller and coil/power amplifier model.
R_coil = 1.0;             % equivalent control-coil resistance, ohm
L_coil = 20e-3;           % equivalent control-coil inductance, H
Udc = 120;                % voltage saturation, V
i_actual0 = 0;            % initial actual control current, A

% Current-loop gains. These values give a practical preliminary current loop
% without assuming an unrealistically fast ideal current source.
Kp_cur = 80;              % V/A
Ki_cur = 3000;            % V/(A*s)
u_int_max = Udc;          % maximum integral voltage contribution, V
ierr_int_limit = u_int_max / Ki_cur;

% Physical travel protection.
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
assignin("base", "R_coil", R_coil);
assignin("base", "L_coil", L_coil);
assignin("base", "Udc", Udc);
assignin("base", "i_actual0", i_actual0);
assignin("base", "Kp_cur", Kp_cur);
assignin("base", "Ki_cur", Ki_cur);
assignin("base", "u_int_max", u_int_max);
assignin("base", "ierr_int_limit", ierr_int_limit);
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
x0 = 35; y0 = 55; dx = 100; dy = 70;

add_block("simulink/Sources/Constant", model + "/z_ref", ...
    "Value", "z_ref", ...
    "Position", [x0 y0 x0+70 y0+30]);

add_block("simulink/Math Operations/Sum", model + "/Position error", ...
    "Inputs", "+-", ...
    "Position", [x0+dx y0-5 x0+dx+35 y0+35]);

add_block("simulink/Math Operations/Gain", model + "/Kp current gain", ...
    "Gain", "Kp_i", ...
    "Position", [x0+2*dx y0-10 x0+2*dx+75 y0+40]);

add_block("simulink/Continuous/Integrator", model + "/Position error integral", ...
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

add_block("simulink/Math Operations/Sum", model + "/Outer current command", ...
    "Inputs", "+++-", ...
    "Position", [x0+3.25*dx y0+30 x0+3.25*dx+40 y0+90]);

add_block("simulink/Discontinuities/Saturation", model + "/Current reference saturation", ...
    "UpperLimit", "ic_max", ...
    "LowerLimit", "-ic_max", ...
    "Position", [x0+4.1*dx y0+35 x0+4.1*dx+90 y0+85]);

add_block("simulink/Math Operations/Sum", model + "/Current tracking error", ...
    "Inputs", "+-", ...
    "Position", [x0+5.1*dx y0+35 x0+5.1*dx+35 y0+85]);

add_block("simulink/Math Operations/Gain", model + "/Current P voltage gain", ...
    "Gain", "Kp_cur", ...
    "Position", [x0+6*dx y0+5 x0+6*dx+80 y0+45]);

add_block("simulink/Continuous/Integrator", model + "/Current error integral", ...
    "InitialCondition", "0", ...
    "LimitOutput", "on", ...
    "UpperSaturationLimit", "ierr_int_limit", ...
    "LowerSaturationLimit", "-ierr_int_limit", ...
    "Position", [x0+6*dx y0+75 x0+6*dx+45 y0+120]);

add_block("simulink/Math Operations/Gain", model + "/Current I voltage gain", ...
    "Gain", "Ki_cur", ...
    "Position", [x0+6.65*dx y0+75 x0+6.65*dx+80 y0+120]);

add_block("simulink/Math Operations/Sum", model + "/Voltage command", ...
    "Inputs", "++", ...
    "Position", [x0+7.55*dx y0+38 x0+7.55*dx+40 y0+88]);

add_block("simulink/Discontinuities/Saturation", model + "/Power amplifier voltage limit", ...
    "UpperLimit", "Udc", ...
    "LowerLimit", "-Udc", ...
    "Position", [x0+8.3*dx y0+35 x0+8.3*dx+95 y0+85]);

add_block("simulink/Math Operations/Gain", model + "/Coil resistance R", ...
    "Gain", "R_coil", ...
    "Position", [x0+8.3*dx y0+145 x0+8.3*dx+90 y0+190]);

add_block("simulink/Math Operations/Sum", model + "/Coil voltage balance", ...
    "Inputs", "+-", ...
    "Position", [x0+9.45*dx y0+40 x0+9.45*dx+40 y0+90]);

add_block("simulink/Math Operations/Gain", model + "/1 over L", ...
    "Gain", "1/L_coil", ...
    "Position", [x0+10.15*dx y0+35 x0+10.15*dx+75 y0+85]);

add_block("simulink/Continuous/Integrator", model + "/Actual control current", ...
    "InitialCondition", "i_actual0", ...
    "Position", [x0+10.9*dx y0+35 x0+10.9*dx+50 y0+85]);

add_block("simulink/Signal Routing/Mux", model + "/Mux ic_actual z", ...
    "Inputs", "2", ...
    "Position", [x0+11.65*dx y0+35 x0+11.65*dx+35 y0+95]);

add_block("simulink/User-Defined Functions/Fcn", model + "/Axial AMB force", ...
    "Expr", "AMB_K*((i0+u(1))^2/((sqrt((g0-u(2))^2+gap_min^2))^2) - (i0-u(1))^2/((sqrt((g0+u(2))^2+gap_min^2))^2))", ...
    "Position", [x0+12.35*dx y0+35 x0+12.35*dx+145 y0+85]);

add_block("simulink/Sources/Constant", model + "/Rotor weight", ...
    "Value", "m*g_const", ...
    "Position", [x0+12.35*dx y0+dy+35 x0+12.35*dx+90 y0+dy+65]);

add_block("simulink/Math Operations/Sum", model + "/Net axial force", ...
    "Inputs", "+-", ...
    "Position", [x0+13.95*dx y0+40 x0+13.95*dx+40 y0+90]);

add_block("simulink/Math Operations/Gain", model + "/1 over m", ...
    "Gain", "1/m", ...
    "Position", [x0+14.65*dx y0+35 x0+14.65*dx+70 y0+85]);

add_block("simulink/Continuous/Integrator", model + "/Velocity zdot", ...
    "InitialCondition", "v0", ...
    "Position", [x0+15.45*dx y0+35 x0+15.45*dx+45 y0+85]);

add_block("simulink/Continuous/Integrator", model + "/Position z", ...
    "InitialCondition", "z0", ...
    "LimitOutput", "on", ...
    "UpperSaturationLimit", "z_limit", ...
    "LowerSaturationLimit", "-z_limit", ...
    "Position", [x0+16.15*dx y0+35 x0+16.15*dx+45 y0+85]);

add_block("simulink/Sinks/To Workspace", model + "/z_to_workspace", ...
    "VariableName", "z_axial", ...
    "SaveFormat", "Timeseries", ...
    "Position", [x0+17*dx y0-45 x0+17*dx+95 y0-15]);

add_block("simulink/Sinks/To Workspace", model + "/zdot_to_workspace", ...
    "VariableName", "zdot_axial", ...
    "SaveFormat", "Timeseries", ...
    "Position", [x0+17*dx y0 x0+17*dx+95 y0+30]);

add_block("simulink/Sinks/To Workspace", model + "/ic_ref_to_workspace", ...
    "VariableName", "ic_ref", ...
    "SaveFormat", "Timeseries", ...
    "Position", [x0+4.1*dx y0-45 x0+4.1*dx+95 y0-15]);

add_block("simulink/Sinks/To Workspace", model + "/ic_actual_to_workspace", ...
    "VariableName", "ic_actual", ...
    "SaveFormat", "Timeseries", ...
    "Position", [x0+10.9*dx y0-45 x0+10.9*dx+110 y0-15]);

add_block("simulink/Sinks/To Workspace", model + "/u_amp_to_workspace", ...
    "VariableName", "u_amp", ...
    "SaveFormat", "Timeseries", ...
    "Position", [x0+8.3*dx y0-45 x0+8.3*dx+95 y0-15]);

add_block("simulink/Sinks/To Workspace", model + "/Fm_to_workspace", ...
    "VariableName", "Fm_axial", ...
    "SaveFormat", "Timeseries", ...
    "Position", [x0+13.2*dx y0-45 x0+13.2*dx+95 y0-15]);

add_block("simulink/Sinks/Scope", model + "/Axial response scope", ...
    "Position", [x0+17*dx y0+70 x0+17*dx+135 y0+135]);

%% Connections
add_line(model, "z_ref/1", "Position error/1", "autorouting", "on");
add_line(model, "Position z/1", "Position error/2", "autorouting", "on");
add_line(model, "Position error/1", "Kp current gain/1", "autorouting", "on");
add_line(model, "Kp current gain/1", "Outer current command/1", "autorouting", "on");
add_line(model, "Position error/1", "Position error integral/1", "autorouting", "on");
add_line(model, "Position error integral/1", "Ki current gain/1", "autorouting", "on");
add_line(model, "Ki current gain/1", "Outer current command/2", "autorouting", "on");
add_line(model, "ic_ff/1", "Outer current command/3", "autorouting", "on");
add_line(model, "Velocity zdot/1", "Kd velocity gain/1", "autorouting", "on");
add_line(model, "Kd velocity gain/1", "Outer current command/4", "autorouting", "on");
add_line(model, "Outer current command/1", "Current reference saturation/1", "autorouting", "on");

add_line(model, "Current reference saturation/1", "Current tracking error/1", "autorouting", "on");
add_line(model, "Actual control current/1", "Current tracking error/2", "autorouting", "on");
add_line(model, "Current tracking error/1", "Current P voltage gain/1", "autorouting", "on");
add_line(model, "Current P voltage gain/1", "Voltage command/1", "autorouting", "on");
add_line(model, "Current tracking error/1", "Current error integral/1", "autorouting", "on");
add_line(model, "Current error integral/1", "Current I voltage gain/1", "autorouting", "on");
add_line(model, "Current I voltage gain/1", "Voltage command/2", "autorouting", "on");
add_line(model, "Voltage command/1", "Power amplifier voltage limit/1", "autorouting", "on");

add_line(model, "Power amplifier voltage limit/1", "Coil voltage balance/1", "autorouting", "on");
add_line(model, "Actual control current/1", "Coil resistance R/1", "autorouting", "on");
add_line(model, "Coil resistance R/1", "Coil voltage balance/2", "autorouting", "on");
add_line(model, "Coil voltage balance/1", "1 over L/1", "autorouting", "on");
add_line(model, "1 over L/1", "Actual control current/1", "autorouting", "on");

add_line(model, "Actual control current/1", "Mux ic_actual z/1", "autorouting", "on");
add_line(model, "Position z/1", "Mux ic_actual z/2", "autorouting", "on");
add_line(model, "Mux ic_actual z/1", "Axial AMB force/1", "autorouting", "on");
add_line(model, "Axial AMB force/1", "Net axial force/1", "autorouting", "on");
add_line(model, "Rotor weight/1", "Net axial force/2", "autorouting", "on");
add_line(model, "Net axial force/1", "1 over m/1", "autorouting", "on");
add_line(model, "1 over m/1", "Velocity zdot/1", "autorouting", "on");
add_line(model, "Velocity zdot/1", "Position z/1", "autorouting", "on");

add_line(model, "Position z/1", "z_to_workspace/1", "autorouting", "on");
add_line(model, "Velocity zdot/1", "zdot_to_workspace/1", "autorouting", "on");
add_line(model, "Current reference saturation/1", "ic_ref_to_workspace/1", "autorouting", "on");
add_line(model, "Actual control current/1", "ic_actual_to_workspace/1", "autorouting", "on");
add_line(model, "Power amplifier voltage limit/1", "u_amp_to_workspace/1", "autorouting", "on");
add_line(model, "Axial AMB force/1", "Fm_to_workspace/1", "autorouting", "on");
add_line(model, "Position z/1", "Axial response scope/1", "autorouting", "on");

%% Add model notes
annotationText = strjoin([
    "Axial 1-DOF AMB model with outer PID, inner current PI, R-L coil, and voltage limit"
    "m = " + string(round(m)) + " kg, g0 = " + string(g0*1000) + " mm, i0 = " + string(i0) + " A"
    "Outer PID: Kp_i = " + string(Kp_i) + " A/m, Ki_i = " + string(Ki_i) + " A/(m*s), Kd_i = " + string(Kd_i) + " A/(m/s)"
    "Current loop: Kp_cur = " + string(Kp_cur) + " V/A, Ki_cur = " + string(Ki_cur) + " V/(A*s)"
    "Coil: R = " + string(R_coil) + " ohm, L = " + string(L_coil) + " H, voltage limit = +/-" + string(Udc) + " V"
    "Dynamics: m*zddot = Fm - m*g; coil: di/dt = (u - R*i)/L"
    ], newline);
notePath = model + "/Model notes";
add_block("built-in/Note", notePath, ...
    "Text", annotationText, ...
    "Position", [70 330 720 455]);

save_system(model, slxFile);

fprintf("Created %s\\n", slxFile);
fprintf("Baseline parameters: m = %.0f kg, g0 = %.4g m, i0 = %.2f A, ic_ff = %.3f A, AMB_K = %.4g\\n", ...
    m, g0, i0, ic_ff, AMB_K);
fprintf("Outer PID: Kp_i = %.3g A/m, Ki_i = %.3g A/(m*s), Kd_i = %.3g A/(m/s)\\n", ...
    Kp_i, Ki_i, Kd_i);
fprintf("Current loop and coil: Kp_cur = %.3g V/A, Ki_cur = %.3g V/(A*s), R = %.3g ohm, L = %.3g H, Udc = %.3g V\\n", ...
    Kp_cur, Ki_cur, R_coil, L_coil, Udc);
fprintf("Run with: sim('%s')\\n", model);

%% Run one baseline simulation and plot results
simOut = sim(model);

z_axial = getSimulationSignal(simOut, "z_axial");
zdot_axial = getSimulationSignal(simOut, "zdot_axial");
ic_ref = getSimulationSignal(simOut, "ic_ref");
ic_actual = getSimulationSignal(simOut, "ic_actual");
u_amp = getSimulationSignal(simOut, "u_amp");
Fm_axial = getSimulationSignal(simOut, "Fm_axial");

figure("Name", "AMB axial 1DOF PID with R-L coil and voltage limit", "Color", "w");

subplot(5, 1, 1);
plot(z_axial.Time, squeeze(z_axial.Data) * 1000, "LineWidth", 1.2);
grid on;
yline(z_limit * 1000, "--r", "protection +");
yline(-z_limit * 1000, "--r", "protection -");
yline(0, ":k", "center");
ylabel("z / mm");
title("Axial displacement");

subplot(5, 1, 2);
plot(zdot_axial.Time, squeeze(zdot_axial.Data), "LineWidth", 1.2);
grid on;
ylabel("zdot / m/s");
title("Axial velocity");

subplot(5, 1, 3);
plot(ic_ref.Time, squeeze(ic_ref.Data), "--", "LineWidth", 1.1);
hold on;
plot(ic_actual.Time, squeeze(ic_actual.Data), "LineWidth", 1.2);
grid on;
ylabel("i / A");
legend("ic ref", "ic actual", "Location", "best");
title("Current reference vs actual current");

subplot(5, 1, 4);
plot(u_amp.Time, squeeze(u_amp.Data), "LineWidth", 1.2);
grid on;
yline(Udc, "--r", "+Udc");
yline(-Udc, "--r", "-Udc");
ylabel("u / V");
title("Power amplifier voltage");

subplot(5, 1, 5);
plot(Fm_axial.Time, squeeze(Fm_axial.Data) / 1000, "LineWidth", 1.2);
grid on;
ylabel("Fm / kN");
xlabel("Time / s");
title("Axial magnetic force");

fprintf("Baseline simulation completed. Final z = %.6g mm, final ic_ref = %.6g A, final ic_actual = %.6g A, final u = %.6g V, final Fm = %.6g N\\n", ...
    z_axial.Data(end) * 1000, ic_ref.Data(end), ic_actual.Data(end), u_amp.Data(end), Fm_axial.Data(end));

function sig = getSimulationSignal(simOut, varName)
    try
        sig = simOut.get(varName);
    catch
        sig = evalin("base", varName);
    end
end
