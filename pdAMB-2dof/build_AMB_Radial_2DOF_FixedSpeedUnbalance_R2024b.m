% build_AMB_Radial_2DOF_FixedSpeedUnbalance_R2024b.m
% Step 3 radial AMB model: add a fixed-speed rotating unbalance force to the
% verified Step 1/2 ideal-current-source model.

clear; clc;

baseModel = "AMB_Radial_2DOF_ReturnToCenter_R2024b";
model = "AMB_Radial_2DOF_FixedSpeedUnbalance_R2024b";
slxFile = model + ".slx";

if ~isfile(baseModel + ".slx")
    error("Base model not found. Run build_AMB_Radial_2DOF_ReturnToCenter_R2024b.m first.");
end

if bdIsLoaded(baseModel)
    close_system(baseModel, 0);
end
if bdIsLoaded(model)
    close_system(model, 0);
end
if isfile(slxFile)
    delete(slxFile);
end

%% Parameters retained from the verified return-to-center model
m = 1200;
gr0 = 0.8e-3;
ir0 = 10;
ir_max = 9;
Fr_peak = 6e3;
Kr = Fr_peak * gr0^2 / (ir0 + ir_max)^2;
gap_reg = 0.15 * gr0;

Kp_r = 2.5e4;
Ki_r = 1.0e5;
Kd_r = 250;
i_int_max = 1.0;
e_int_limit = i_int_max / Ki_r;

x_ref = 0;
y_ref = 0;
x_init = 0;               % centered initial condition isolates unbalance response
y_init = 0;
xdot_init = 0;
ydot_init = 0;

warning_radius = 0.30e-3;
backup_clearance = 0.45e-3;
acceptance_radius = 0.95 * backup_clearance;

%% Step 3 fixed-speed unbalance parameters
speed_rpm = 13000;         % maximum operating speed, rpm
omega = speed_rpm * 2*pi/60;
rotation_frequency = speed_rpm / 60;
unbalance_gmm = 882;       % baseline residual unbalance, g*mm
unbalance_kgm = unbalance_gmm * 1e-6;
unbalance_force_amplitude = unbalance_kgm * omega^2;
phase0 = 0;                % Fx = Fu*cos(wt), Fy = Fu*sin(wt)
t_stop = 0.5;

parameterNames = [
    "m", "gr0", "ir0", "ir_max", "Fr_peak", "Kr", "gap_reg", ...
    "Kp_r", "Ki_r", "Kd_r", "i_int_max", "e_int_limit", ...
    "x_ref", "y_ref", "x_init", "y_init", "xdot_init", "ydot_init", ...
    "warning_radius", "backup_clearance", "acceptance_radius", ...
    "speed_rpm", "omega", "rotation_frequency", "unbalance_gmm", ...
    "unbalance_kgm", "unbalance_force_amplitude", "phase0"
    ];
for parameterName = parameterNames
    assignin("base", parameterName, eval(parameterName));
end

%% Derive a new model without modifying the Step 1/2 model
load_system(baseModel);
save_system(baseModel, slxFile);
close_system(baseModel, 0);
load_system(model);

set_param(model, ...
    "StopTime", num2str(t_stop), ...
    "Solver", "ode15s", ...
    "RelTol", "1e-5", ...
    "AbsTol", "1e-8", ...
    "MaxStep", "2e-5", ...
    "SaveOutput", "on", ...
    "ReturnWorkspaceOutputs", "on");

axisNames = ["X", "Y"];
axisLower = ["x", "y"];
rowBase = [70, 360];
phaseExpression = ["phase0+pi/2", "phase0"];

for axisIndex = 1:2
    axisName = axisNames(axisIndex);
    axisLowerName = axisLower(axisIndex);
    y0 = rowBase(axisIndex);

    oldLine = get_param(model + "/" + axisName + " AMB force", "LineHandles");
    delete_line(oldLine.Outport);

    add_block("simulink/Sources/Sine Wave", model + "/" + axisName + " unbalance force", ...
        "Amplitude", "unbalance_force_amplitude", ...
        "Frequency", "omega", ...
        "Phase", phaseExpression(axisIndex), ...
        "Position", [720 y0+100 820 y0+130]);

    add_block("simulink/Math Operations/Sum", model + "/" + axisName + " net radial force", ...
        "Inputs", "++", ...
        "Position", [875 y0+15 905 y0+70]);

    set_param(model + "/" + axisName + " 1 over m", ...
        "Position", [950 y0+15 1020 y0+65]);
    set_param(model + "/" + axisName + " velocity", ...
        "Position", [1060 y0+15 1105 y0+65]);
    set_param(model + "/" + axisName + " position", ...
        "Position", [1145 y0+15 1190 y0+65]);

    add_block("simulink/Sinks/To Workspace", model + "/F" + axisLowerName + "_unbalance_to_workspace", ...
        "VariableName", "F" + axisLowerName + "_unbalance", ...
        "SaveFormat", "Timeseries", ...
        "Position", [720 y0+145 850 y0+175]);

    add_line(model, axisName + " AMB force/1", axisName + " net radial force/1", "autorouting", "on");
    add_line(model, axisName + " AMB force/1", ...
        "F" + axisLowerName + "_to_workspace/1", "autorouting", "on");
    add_line(model, axisName + " unbalance force/1", axisName + " net radial force/2", "autorouting", "on");
    add_line(model, axisName + " net radial force/1", axisName + " 1 over m/1", "autorouting", "on");
    add_line(model, axisName + " unbalance force/1", ...
        "F" + axisLowerName + "_unbalance_to_workspace/1", "autorouting", "on");
end

annotationText = strjoin([
    "Radial 2-DOF AMB - Step 3: fixed-speed rotating unbalance"
    "Rigid translational rotor with ideal current-source PID control"
    "Fx_unbalance = U*omega^2*cos(omega*t+phase0)"
    "Fy_unbalance = U*omega^2*sin(omega*t+phase0)"
    "Speed = " + string(speed_rpm) + " rpm; residual unbalance = " + string(unbalance_gmm) + " g*mm"
    "Unbalance force amplitude = " + string(unbalance_force_amplitude) + " N"
    "No R-L coil, voltage limit, gyroscopic effect, bending mode, or backup-bearing contact"
    ], newline);
annotationHandles = find_system(model, "FindAll", "on", "Type", "annotation");
if ~isempty(annotationHandles)
    set_param(annotationHandles(1), "Text", annotationText);
end

save_system(model, slxFile);

fprintf("Created %s\n", slxFile);
fprintf("Fixed speed = %.0f rpm (%.6g Hz), omega = %.6g rad/s\n", ...
    speed_rpm, rotation_frequency, omega);
fprintf("Residual unbalance = %.6g g*mm; rotating force amplitude = %.6g N\n", ...
    unbalance_gmm, unbalance_force_amplitude);

%% Baseline simulation and Step 3 checks
simOut = sim(model);

x_radial = getSimulationSignal(simOut, "x_radial");
y_radial = getSimulationSignal(simOut, "y_radial");
ix_control = getSimulationSignal(simOut, "ix_control");
iy_control = getSimulationSignal(simOut, "iy_control");
Fx_AMB = getSimulationSignal(simOut, "Fx_AMB");
Fy_AMB = getSimulationSignal(simOut, "Fy_AMB");
Fx_unbalance = getSimulationSignal(simOut, "Fx_unbalance");
Fy_unbalance = getSimulationSignal(simOut, "Fy_unbalance");
radius_radial = getSimulationSignal(simOut, "radius_radial");

t = x_radial.Time;
xData = squeeze(x_radial.Data);
yData = squeeze(y_radial.Data);
ixData = squeeze(ix_control.Data);
iyData = squeeze(iy_control.Data);
FxAMBData = squeeze(Fx_AMB.Data);
FyAMBData = squeeze(Fy_AMB.Data);
FxUnbData = squeeze(Fx_unbalance.Data);
FyUnbData = squeeze(Fy_unbalance.Data);
rData = squeeze(radius_radial.Data);

steadyMask = t >= (t_stop - 0.20);
tSteady = t(steadyMask);
xSteady = xData(steadyMask);
ySteady = yData(steadyMask);
rSteady = rData(steadyMask);

maxRadius = max(rData);
steadyMeanRadius = mean(rSteady);
steadyMinRadius = min(rSteady);
steadyMaxRadius = max(rSteady);
steadyOrbitVariation = (steadyMaxRadius - steadyMinRadius) / max(steadyMeanRadius, eps);
halfIndex = floor(numel(rSteady)/2);
firstHalfRmsRadius = sqrt(mean(rSteady(1:halfIndex).^2));
secondHalfRmsRadius = sqrt(mean(rSteady(halfIndex+1:end).^2));
steadyGrowthRatio = (secondHalfRmsRadius - firstHalfRmsRadius) / max(firstHalfRmsRadius, eps);
peakCurrent = max([abs(ixData); abs(iyData)]);
currentSaturationRatio = mean((abs(ixData) >= 0.999*ir_max) | (abs(iyData) >= 0.999*ir_max));
peakAMBForce = max([abs(FxAMBData); abs(FyAMBData)]);

sampleTime = median(diff(tSteady));
sampleFrequency = 1/sampleTime;
xDetrended = xSteady - mean(xSteady);
nSamples = numel(xDetrended);
frequencyAxis = (0:nSamples-1)' * sampleFrequency / nSamples;
spectrum = abs(fft(xDetrended));
positiveMask = frequencyAxis > 0 & frequencyAxis <= sampleFrequency/2;
positiveFrequencies = frequencyAxis(positiveMask);
positiveSpectrum = spectrum(positiveMask);
[~, dominantIndex] = max(positiveSpectrum);
dominantFrequency = positiveFrequencies(dominantIndex);
frequencyError = abs(dominantFrequency - rotation_frequency) / rotation_frequency;

passRadius = maxRadius < warning_radius;
passCurrent = currentSaturationRatio < 0.05;
passSynchronous = frequencyError < 0.02;
passBoundedOrbit = steadyGrowthRatio < 0.05;
step3Pass = passRadius && passCurrent && passSynchronous && passBoundedOrbit;

figure("Name", "Radial AMB 2DOF Step 3 fixed-speed unbalance", "Color", "w");

subplot(3, 2, 1);
plot(t, xData*1e3, "LineWidth", 1.0); hold on;
plot(t, yData*1e3, "LineWidth", 1.0);
grid on; ylabel("Position / mm"); title("X/Y displacement");
legend("x", "y");

subplot(3, 2, 2);
plot(xSteady*1e3, ySteady*1e3, "LineWidth", 1.0);
axis equal; grid on; xlabel("x / mm"); ylabel("y / mm");
title("Steady rotor-center orbit");

subplot(3, 2, 3);
plot(t, rData*1e3, "LineWidth", 1.0); hold on;
yline(warning_radius*1e3, "--r", "warning");
grid on; ylabel("Radius / mm"); title("Radial displacement magnitude");

subplot(3, 2, 4);
plot(t, ixData, "LineWidth", 1.0); hold on;
plot(t, iyData, "LineWidth", 1.0);
yline(ir_max, "--r"); yline(-ir_max, "--r");
grid on; ylabel("Current / A"); title("Control current");
legend("ix", "iy");

subplot(3, 2, 5);
plot(t, FxUnbData/1e3, "LineWidth", 1.0); hold on;
plot(t, FyUnbData/1e3, "LineWidth", 1.0);
grid on; xlabel("Time / s"); ylabel("Force / kN"); title("Rotating unbalance force");
legend("Fx unbalance", "Fy unbalance");

subplot(3, 2, 6);
plot(t, FxAMBData/1e3, "LineWidth", 1.0); hold on;
plot(t, FyAMBData/1e3, "LineWidth", 1.0);
grid on; xlabel("Time / s"); ylabel("Force / kN"); title("AMB control force");
legend("Fx AMB", "Fy AMB");

fprintf("\nStep 3 acceptance results\n");
fprintf("Maximum radius = %.6g mm; warning limit = %.6g mm; pass = %d\n", ...
    maxRadius*1e3, warning_radius*1e3, passRadius);
fprintf("Steady orbit mean radius = %.6g mm; variation = %.6g %%\n", ...
    steadyMeanRadius*1e3, steadyOrbitVariation*100);
fprintf("Steady radial RMS growth ratio = %.6g %%; limit = 5 %%; pass = %d\n", ...
    steadyGrowthRatio*100, passBoundedOrbit);
fprintf("Peak control current = %.6g A; saturation ratio = %.6g %%; pass = %d\n", ...
    peakCurrent, currentSaturationRatio*100, passCurrent);
fprintf("Peak single-axis AMB force = %.6g N\n", peakAMBForce);
fprintf("Dominant X response frequency = %.6g Hz; rotation frequency = %.6g Hz; error = %.6g %%; pass = %d\n", ...
    dominantFrequency, rotation_frequency, frequencyError*100, passSynchronous);
fprintf("Bounded steady orbit pass = %d\n", passBoundedOrbit);
fprintf("Overall Step 3 pass = %d\n", step3Pass);

function sig = getSimulationSignal(simOut, varName)
    try
        sig = simOut.get(varName);
    catch
        sig = evalin("base", varName);
    end
end
