% build_AMB_Radial_2DOF_ReturnToCenter_R2024b.m
% Step 1 radial AMB model: X/Y return-to-center response with ideal current
% sources. Rotor speed, unbalance, coil R-L dynamics, amplifier voltage
% limits, and backup-bearing contact are intentionally excluded.

clear; clc;

model = "AMB_Radial_2DOF_ReturnToCenter_R2024b";
slxFile = model + ".slx";

if bdIsLoaded(model)
    close_system(model, 0);
end

if isfile(slxFile)
    delete(slxFile);
end

%% Confirmed preliminary design parameters
m = 1200;                  % equivalent translating rotor mass, kg
gr0 = 0.8e-3;              % nominal radial air gap per side, m
ir0 = 10;                  % radial bias current, A
ir_max = 9;                % control current limit, A
Fr_peak = 6e3;             % target peak force per control axis, N
i_side_peak = ir0 + ir_max;

% Differential nonlinear force coefficient:
% Fq = Kr*((ir0+iq)^2/(gr0-q)^2 - (ir0-iq)^2/(gr0+q)^2)
Kr = Fr_peak * gr0^2 / i_side_peak^2;
gap_reg = 0.15 * gr0;      % numerical gap regularization, m

% Linearized quantities at the geometric center. The regularization is not
% included in these preliminary hand-check quantities.
force_per_current = 4 * Kr * ir0 / gr0^2;
negative_stiffness = 4 * Kr * ir0^2 / gr0^3;
minimum_Kp = negative_stiffness / force_per_current;

%% X/Y outer PID position controller
% iq = Kp*eq + Ki*integral(eq) - Kd*qdot, where eq = qref - q.
Kp_r = 2.5e4;              % A/m
Ki_r = 1.0e5;              % A/(m*s)
Kd_r = 250;                % A/(m/s)
i_int_max = 1.0;           % integral contribution limit, A
e_int_limit = i_int_max / Ki_r;

%% Initial condition and acceptance limits
x_ref = 0;
y_ref = 0;
x_init = 0.05e-3;          % m
y_init = 0.05e-3;          % m
xdot_init = 0;
ydot_init = 0;

warning_radius = 0.30e-3;  % monitoring threshold only, m
backup_clearance = 0.45e-3;% contact is not modeled in Step 1, m
acceptance_radius = 0.95 * backup_clearance;
final_radius_limit = 0.02e-3;
t_stop = 0.5;

parameterNames = [
    "m", "gr0", "ir0", "ir_max", "Fr_peak", "Kr", "gap_reg", ...
    "force_per_current", "negative_stiffness", "minimum_Kp", ...
    "Kp_r", "Ki_r", "Kd_r", "i_int_max", "e_int_limit", ...
    "x_ref", "y_ref", "x_init", "y_init", "xdot_init", "ydot_init", ...
    "warning_radius", "backup_clearance", "acceptance_radius", ...
    "final_radius_limit"
    ];

for parameterName = parameterNames
    assignin("base", parameterName, eval(parameterName));
end

%% Create model
new_system(model);
open_system(model);

set_param(model, ...
    "StopTime", num2str(t_stop), ...
    "Solver", "ode15s", ...
    "RelTol", "1e-5", ...
    "AbsTol", "1e-8", ...
    "MaxStep", "1e-4", ...
    "SaveOutput", "on", ...
    "ReturnWorkspaceOutputs", "on");

axisNames = ["X", "Y"];
axisLower = ["x", "y"];
axisRefs = ["x_ref", "y_ref"];
axisPositions = ["x_init", "y_init"];
axisVelocities = ["xdot_init", "ydot_init"];
rowBase = [70, 360];

for axisIndex = 1:2
    axisName = axisNames(axisIndex);
    axisLowerName = axisLower(axisIndex);
    y0 = rowBase(axisIndex);

    add_block("simulink/Sources/Constant", model + "/" + axisName + " reference", ...
        "Value", axisRefs(axisIndex), ...
        "Position", [35 y0 105 y0+30]);

    add_block("simulink/Math Operations/Sum", model + "/" + axisName + " position error", ...
        "Inputs", "+-", ...
        "Position", [145 y0-5 180 y0+35]);

    add_block("simulink/Math Operations/Gain", model + "/" + axisName + " Kp", ...
        "Gain", "Kp_r", ...
        "Position", [225 y0-35 300 y0+5]);

    add_block("simulink/Continuous/Integrator", model + "/" + axisName + " error integral", ...
        "InitialCondition", "0", ...
        "LimitOutput", "on", ...
        "UpperSaturationLimit", "e_int_limit", ...
        "LowerSaturationLimit", "-e_int_limit", ...
        "Position", [225 y0+30 270 y0+75]);

    add_block("simulink/Math Operations/Gain", model + "/" + axisName + " Ki", ...
        "Gain", "Ki_r", ...
        "Position", [305 y0+30 380 y0+75]);

    add_block("simulink/Math Operations/Gain", model + "/" + axisName + " Kd velocity", ...
        "Gain", "Kd_r", ...
        "Position", [225 y0+95 315 y0+140]);

    add_block("simulink/Math Operations/Sum", model + "/" + axisName + " current command", ...
        "Inputs", "++-", ...
        "Position", [420 y0+10 460 y0+70]);

    add_block("simulink/Discontinuities/Saturation", model + "/" + axisName + " current saturation", ...
        "UpperLimit", "ir_max", ...
        "LowerLimit", "-ir_max", ...
        "Position", [505 y0+15 590 y0+65]);

    add_block("simulink/Signal Routing/Mux", model + "/" + axisName + " mux current position", ...
        "Inputs", "2", ...
        "Position", [635 y0+10 670 y0+75]);

    forceExpression = "Kr*((ir0+u(1))^2/((gr0-u(2))^2+gap_reg^2)" + ...
        " - (ir0-u(1))^2/((gr0+u(2))^2+gap_reg^2))";
    add_block("simulink/User-Defined Functions/Fcn", model + "/" + axisName + " AMB force", ...
        "Expr", forceExpression, ...
        "Position", [715 y0+15 865 y0+65]);

    add_block("simulink/Math Operations/Gain", model + "/" + axisName + " 1 over m", ...
        "Gain", "1/m", ...
        "Position", [910 y0+15 980 y0+65]);

    add_block("simulink/Continuous/Integrator", model + "/" + axisName + " velocity", ...
        "InitialCondition", axisVelocities(axisIndex), ...
        "Position", [1025 y0+15 1070 y0+65]);

    add_block("simulink/Continuous/Integrator", model + "/" + axisName + " position", ...
        "InitialCondition", axisPositions(axisIndex), ...
        "Position", [1115 y0+15 1160 y0+65]);

    add_block("simulink/Sinks/To Workspace", model + "/" + axisLowerName + "_to_workspace", ...
        "VariableName", axisLowerName + "_radial", ...
        "SaveFormat", "Timeseries", ...
        "Position", [1210 y0-45 1315 y0-15]);

    add_block("simulink/Sinks/To Workspace", model + "/" + axisLowerName + "dot_to_workspace", ...
        "VariableName", axisLowerName + "dot_radial", ...
        "SaveFormat", "Timeseries", ...
        "Position", [1210 y0 1315 y0+30]);

    add_block("simulink/Sinks/To Workspace", model + "/i" + axisLowerName + "_to_workspace", ...
        "VariableName", "i" + axisLowerName + "_control", ...
        "SaveFormat", "Timeseries", ...
        "Position", [505 y0-45 610 y0-15]);

    add_block("simulink/Sinks/To Workspace", model + "/F" + axisLowerName + "_to_workspace", ...
        "VariableName", "F" + axisLowerName + "_AMB", ...
        "SaveFormat", "Timeseries", ...
        "Position", [730 y0-45 835 y0-15]);

    add_line(model, axisName + " reference/1", axisName + " position error/1", "autorouting", "on");
    add_line(model, axisName + " position/1", axisName + " position error/2", "autorouting", "on");
    add_line(model, axisName + " position error/1", axisName + " Kp/1", "autorouting", "on");
    add_line(model, axisName + " Kp/1", axisName + " current command/1", "autorouting", "on");
    add_line(model, axisName + " position error/1", axisName + " error integral/1", "autorouting", "on");
    add_line(model, axisName + " error integral/1", axisName + " Ki/1", "autorouting", "on");
    add_line(model, axisName + " Ki/1", axisName + " current command/2", "autorouting", "on");
    add_line(model, axisName + " velocity/1", axisName + " Kd velocity/1", "autorouting", "on");
    add_line(model, axisName + " Kd velocity/1", axisName + " current command/3", "autorouting", "on");
    add_line(model, axisName + " current command/1", axisName + " current saturation/1", "autorouting", "on");
    add_line(model, axisName + " current saturation/1", axisName + " mux current position/1", "autorouting", "on");
    add_line(model, axisName + " position/1", axisName + " mux current position/2", "autorouting", "on");
    add_line(model, axisName + " mux current position/1", axisName + " AMB force/1", "autorouting", "on");
    add_line(model, axisName + " AMB force/1", axisName + " 1 over m/1", "autorouting", "on");
    add_line(model, axisName + " 1 over m/1", axisName + " velocity/1", "autorouting", "on");
    add_line(model, axisName + " velocity/1", axisName + " position/1", "autorouting", "on");

    add_line(model, axisName + " position/1", axisLowerName + "_to_workspace/1", "autorouting", "on");
    add_line(model, axisName + " velocity/1", axisLowerName + "dot_to_workspace/1", "autorouting", "on");
    add_line(model, axisName + " current saturation/1", "i" + axisLowerName + "_to_workspace/1", "autorouting", "on");
    add_line(model, axisName + " AMB force/1", "F" + axisLowerName + "_to_workspace/1", "autorouting", "on");
end

%% Radial displacement monitor and scope
add_block("simulink/Signal Routing/Mux", model + "/Mux x y", ...
    "Inputs", "2", ...
    "Position", [1210 655 1245 715]);

add_block("simulink/User-Defined Functions/Fcn", model + "/Radial displacement", ...
    "Expr", "sqrt(u(1)^2+u(2)^2)", ...
    "Position", [1285 660 1405 710]);

add_block("simulink/Sinks/To Workspace", model + "/radius_to_workspace", ...
    "VariableName", "radius_radial", ...
    "SaveFormat", "Timeseries", ...
    "Position", [1450 660 1560 690]);

add_block("simulink/Signal Routing/Mux", model + "/Response mux", ...
    "Inputs", "5", ...
    "Position", [1450 345 1485 455]);

add_block("simulink/Sinks/Scope", model + "/Radial response scope", ...
    "Position", [1530 365 1600 435]);

add_line(model, "X position/1", "Mux x y/1", "autorouting", "on");
add_line(model, "Y position/1", "Mux x y/2", "autorouting", "on");
add_line(model, "Mux x y/1", "Radial displacement/1", "autorouting", "on");
add_line(model, "Radial displacement/1", "radius_to_workspace/1", "autorouting", "on");

add_line(model, "X position/1", "Response mux/1", "autorouting", "on");
add_line(model, "Y position/1", "Response mux/2", "autorouting", "on");
add_line(model, "X current saturation/1", "Response mux/3", "autorouting", "on");
add_line(model, "Y current saturation/1", "Response mux/4", "autorouting", "on");
add_line(model, "Radial displacement/1", "Response mux/5", "autorouting", "on");
add_line(model, "Response mux/1", "Radial response scope/1", "autorouting", "on");

%% Model notes
annotationText = strjoin([
    "Radial 2-DOF AMB - Step 1: return-to-center model"
    "Rigid translational rotor: m*xddot = Fx, m*yddot = Fy"
    "No rotor speed, no unbalance, no R-L coil, no voltage limit, no contact force"
    "Positive current increases attraction in the positive axis direction"
    "Position error: e = reference - position"
    "PID current: i = Kp*e + Ki*integral(e) - Kd*velocity"
    "Nominal radial gap = " + string(gr0*1e3) + " mm; backup clearance monitor = " + string(backup_clearance*1e3) + " mm"
    "Step 1 acceptance: final radius < " + string(final_radius_limit*1e3) + " mm and max radius < " + string(acceptance_radius*1e3) + " mm"
    ], newline);

add_block("built-in/Note", model + "/Model notes", ...
    "Text", annotationText, ...
    "Position", [45 645 750 805]);

save_system(model, slxFile);

fprintf("Created %s\n", slxFile);
fprintf("Kr = %.6g N*m^2/A^2, force/current = %.3f N/A, negative stiffness = %.3g N/m\n", ...
    Kr, force_per_current, negative_stiffness);
fprintf("PID: Kp_r = %.3g A/m, Ki_r = %.3g A/(m*s), Kd_r = %.3g A/(m/s)\n", ...
    Kp_r, Ki_r, Kd_r);
fprintf("Linearized minimum stabilizing Kp = %.3g A/m; selected Kp margin = %.2f\n", ...
    minimum_Kp, Kp_r/minimum_Kp);

%% Baseline simulation, plots, and Step 1 acceptance checks
simOut = sim(model);

x_radial = getSimulationSignal(simOut, "x_radial");
y_radial = getSimulationSignal(simOut, "y_radial");
xdot_radial = getSimulationSignal(simOut, "xdot_radial");
ydot_radial = getSimulationSignal(simOut, "ydot_radial");
ix_control = getSimulationSignal(simOut, "ix_control");
iy_control = getSimulationSignal(simOut, "iy_control");
Fx_AMB = getSimulationSignal(simOut, "Fx_AMB");
Fy_AMB = getSimulationSignal(simOut, "Fy_AMB");
radius_radial = getSimulationSignal(simOut, "radius_radial");

t = x_radial.Time;
xData = squeeze(x_radial.Data);
yData = squeeze(y_radial.Data);
xdotData = squeeze(xdot_radial.Data);
ydotData = squeeze(ydot_radial.Data);
ixData = squeeze(ix_control.Data);
iyData = squeeze(iy_control.Data);
FxData = squeeze(Fx_AMB.Data);
FyData = squeeze(Fy_AMB.Data);
rData = squeeze(radius_radial.Data);

figure("Name", "Radial AMB 2DOF Step 1 response", "Color", "w");

subplot(3, 2, 1);
plot(t, xData*1e3, "LineWidth", 1.2); hold on;
plot(t, yData*1e3, "LineWidth", 1.2);
yline(0, ":k");
grid on; ylabel("Position / mm"); title("X/Y displacement");
legend("x", "y", "center");

subplot(3, 2, 2);
plot(xData*1e3, yData*1e3, "LineWidth", 1.2); hold on;
plot(xData(1)*1e3, yData(1)*1e3, "o");
plot(xData(end)*1e3, yData(end)*1e3, "x");
axis equal; grid on; xlabel("x / mm"); ylabel("y / mm"); title("Rotor center trajectory");
legend("trajectory", "start", "end");

subplot(3, 2, 3);
plot(t, xdotData, "LineWidth", 1.2); hold on;
plot(t, ydotData, "LineWidth", 1.2);
grid on; ylabel("Velocity / m/s"); title("X/Y velocity");
legend("xdot", "ydot");

subplot(3, 2, 4);
plot(t, ixData, "LineWidth", 1.2); hold on;
plot(t, iyData, "LineWidth", 1.2);
yline(ir_max, "--r"); yline(-ir_max, "--r");
grid on; ylabel("Current / A"); title("Control current");
legend("ix", "iy");

subplot(3, 2, 5);
plot(t, FxData/1e3, "LineWidth", 1.2); hold on;
plot(t, FyData/1e3, "LineWidth", 1.2);
grid on; xlabel("Time / s"); ylabel("Force / kN"); title("AMB force");
legend("Fx", "Fy");

subplot(3, 2, 6);
plot(t, rData*1e3, "LineWidth", 1.2); hold on;
yline(warning_radius*1e3, "--", "warning");
yline(backup_clearance*1e3, "--r", "backup clearance");
grid on; xlabel("Time / s"); ylabel("Radius / mm"); title("Radial displacement magnitude");

maxRadius = max(rData);
finalRadius = rData(end);
currentSaturationRatio = mean((abs(ixData) >= 0.999*ir_max) | (abs(iyData) >= 0.999*ir_max));
peakControlCurrent = max([abs(ixData); abs(iyData)]);
peakAMBForce = max([abs(FxData); abs(FyData)]);

lastOutsideFinalBand = find(rData >= final_radius_limit, 1, "last");
if isempty(lastOutsideFinalBand)
    settlingTime = 0;
elseif lastOutsideFinalBand < numel(t)
    settlingTime = t(lastOutsideFinalBand + 1);
else
    settlingTime = NaN;
end

initialSignXCorrect = sign(FxData(1)) == -sign(xData(1));
initialSignYCorrect = sign(FyData(1)) == -sign(yData(1));
passFinalRadius = finalRadius < final_radius_limit;
passMaxRadius = maxRadius < acceptance_radius;
passCurrentSaturation = currentSaturationRatio < 0.05;
step1Pass = initialSignXCorrect && initialSignYCorrect && ...
    passFinalRadius && passMaxRadius && passCurrentSaturation;

fprintf("\nStep 1 acceptance results\n");
fprintf("Initial X force opposes X displacement: %d\n", initialSignXCorrect);
fprintf("Initial Y force opposes Y displacement: %d\n", initialSignYCorrect);
fprintf("Maximum radius = %.6g mm, limit = %.6g mm, pass = %d\n", ...
    maxRadius*1e3, acceptance_radius*1e3, passMaxRadius);
fprintf("Final radius = %.6g mm, limit = %.6g mm, pass = %d\n", ...
    finalRadius*1e3, final_radius_limit*1e3, passFinalRadius);
fprintf("Settling time into final-radius band = %.6g s\n", settlingTime);
fprintf("Peak control current = %.6g A; peak AMB force = %.6g N\n", ...
    peakControlCurrent, peakAMBForce);
fprintf("Current saturation ratio = %.4f %%, limit = 5 %%, pass = %d\n", ...
    currentSaturationRatio*100, passCurrentSaturation);
fprintf("Overall Step 1 pass = %d\n", step1Pass);

function sig = getSimulationSignal(simOut, varName)
    try
        sig = simOut.get(varName);
    catch
        sig = evalin("base", varName);
    end
end
