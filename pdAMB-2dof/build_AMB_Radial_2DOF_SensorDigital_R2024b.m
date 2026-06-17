% build_AMB_Radial_2DOF_SensorDigital_R2024b.m
% Radial 2-DOF AMB extension: sensor noise, measurement low-pass filter,
% zero-order hold, and control computation delay.
%
% This script derives a new model from the existing R-L coil / amplifier
% voltage limit model. The physical plant still uses true rotor position for
% air-gap force calculation. Only the feedback path entering the outer PID
% controller is replaced by measured/digital signals.

clear; clc;

baseModel = "AMB_Radial_2DOF_FixedSpeedUnbalance_RLCoil_VLimit_R2024b";
model = "AMB_Radial_2DOF_SensorDigital_R2024b";
slxFile = model + ".slx";

if ~isfile(baseModel + ".slx")
    error("Base model not found: %s. Run build_AMB_Radial_2DOF_FixedSpeedUnbalance_RLCoil_VLimit_R2024b.m first.", baseModel + ".slx");
end
bdclose("all");
if isfile(slxFile)
    delete(slxFile);
end

%% Baseline plant and controller parameters
m = 1200;
gr0 = 0.8e-3;
ir0 = 10;
ir_max = 9;
Fr_peak = 6e3;
Kr = Fr_peak * gr0^2 / (ir0 + ir_max)^2;
gap_reg = 0.15 * gr0;

Kp_r = 2.5e4;
Ki_r = 2.0e5;              % recommended by the PID tuning sweep
Kd_r = 250;
i_int_max = 1.0;
e_int_limit = i_int_max / Ki_r;

x_ref = 0; y_ref = 0;
x_init = 0; y_init = 0;
xdot_init = 0; ydot_init = 0;
warning_radius = 0.30e-3;
backup_clearance = 0.45e-3;
acceptance_radius = 0.95 * backup_clearance;

speed_rpm = 13000;
omega = speed_rpm * 2*pi/60;
rotation_frequency = speed_rpm / 60;
unbalance_gmm = 882;
unbalance_kgm = unbalance_gmm * 1e-6;
unbalance_force_amplitude = unbalance_kgm * omega^2;
phase0 = 0;

R_coil = 1.0;
L_coil = 20e-3;
Udc = 120;
i_actual0 = 0;
Kp_cur = 80;
Ki_cur = 3000;
u_int_max = Udc;
ierr_int_limit = u_int_max / Ki_cur;
t_stop = 0.5;

%% Sensor and digital-control assumptions
sensor_noise_std = 1.0e-6;       % m, position measurement noise standard deviation
velocity_noise_std = 1.0e-5;     % m/s, equivalent velocity measurement noise
sensor_tau = 0.5e-3;             % s, first-order measurement low-pass time constant
Ts_control = 1.0e-4;             % s, digital controller sample time
control_delay = 2.0e-4;          % s, computation/communication delay
noise_seed_x = 1101;
noise_seed_y = 1201;
noise_seed_xdot = 2101;
noise_seed_ydot = 2201;

parameterNames = [
    "m", "gr0", "ir0", "ir_max", "Fr_peak", "Kr", "gap_reg", ...
    "Kp_r", "Ki_r", "Kd_r", "i_int_max", "e_int_limit", ...
    "x_ref", "y_ref", "x_init", "y_init", "xdot_init", "ydot_init", ...
    "warning_radius", "backup_clearance", "acceptance_radius", ...
    "speed_rpm", "omega", "rotation_frequency", "unbalance_gmm", ...
    "unbalance_kgm", "unbalance_force_amplitude", "phase0", ...
    "R_coil", "L_coil", "Udc", "i_actual0", "Kp_cur", "Ki_cur", ...
    "u_int_max", "ierr_int_limit", "sensor_noise_std", ...
    "velocity_noise_std", "sensor_tau", "Ts_control", "control_delay", ...
    "noise_seed_x", "noise_seed_y", "noise_seed_xdot", "noise_seed_ydot"
    ];
for parameterName = parameterNames
    assignin("base", parameterName, eval(parameterName));
end

%% Derive new model
load_system(baseModel);
save_system(baseModel, slxFile);
close_system(baseModel, 0);
load_system(model);

set_param(model, "StopTime", num2str(t_stop), "Solver", "ode15s", ...
    "RelTol", "1e-5", "AbsTol", "1e-8", "MaxStep", "2e-5", ...
    "SaveOutput", "on", "ReturnWorkspaceOutputs", "on");

axisNames = ["X", "Y"];
axisLower = ["x", "y"];
positionRows = [650, 760];
velocityRows = [870, 980];
positionSeeds = ["noise_seed_x", "noise_seed_y"];
velocitySeeds = ["noise_seed_xdot", "noise_seed_ydot"];

for axisIndex = 1:2
    axisName = axisNames(axisIndex);
    lowerName = axisLower(axisIndex);

    replacePositionFeedback(model, axisName, lowerName, positionRows(axisIndex), positionSeeds(axisIndex));
    replaceVelocityFeedback(model, axisName, lowerName, velocityRows(axisIndex), velocitySeeds(axisIndex));
end

annotationText = strjoin([
    "Radial 2-DOF AMB - sensor and digital-control extension"
    "Base model: fixed-speed unbalance + R-L coil + current PI + amplifier voltage limit"
    "Only controller feedback path uses measured signals; magnetic air-gap force still uses true rotor position"
    "Measurement chain: true signal + noise -> first-order low-pass -> zero-order hold -> transport delay"
    "sensor_noise_std = " + string(sensor_noise_std*1e6) + " um; velocity_noise_std = " + string(velocity_noise_std*1e3) + " mm/s"
    "sensor_tau = " + string(sensor_tau*1e3) + " ms; Ts_control = " + string(Ts_control*1e3) + " ms; delay = " + string(control_delay*1e3) + " ms"
    ], newline);
annotationHandles = find_system(model, "FindAll", "on", "Type", "annotation");
if ~isempty(annotationHandles)
    set_param(annotationHandles(1), "Text", annotationText);
end

save_system(model, slxFile);
fprintf("Created %s\n", slxFile);

%% Baseline comparison: ideal feedback versus sensor/digital feedback
resultsDir = fullfile(pwd, "results", "sensor_digital");
if ~exist(resultsDir, "dir")
    mkdir(resultsDir);
end

idealOut = sim(baseModel);
digitalOut = sim(model);

idealSignals = readSignals(idealOut);
digitalSignals = readSignals(digitalOut);
idealMetrics = calculateMetrics(idealSignals, warning_radius, ir_max, Udc, rotation_frequency, t_stop);
digitalMetrics = calculateMetrics(digitalSignals, warning_radius, ir_max, Udc, rotation_frequency, t_stop);
measurementMetrics = calculateMeasurementMetrics(digitalSignals);

summaryTable = table( ...
    ["Ideal_feedback"; "Sensor_digital_feedback"], ...
    [idealMetrics.maxRadiusMm; digitalMetrics.maxRadiusMm], ...
    [idealMetrics.steadyRmsRadiusMm; digitalMetrics.steadyRmsRadiusMm], ...
    [idealMetrics.peakCurrentActualA; digitalMetrics.peakCurrentActualA], ...
    [idealMetrics.maxTrackingErrorA; digitalMetrics.maxTrackingErrorA], ...
    [idealMetrics.peakVoltageV; digitalMetrics.peakVoltageV], ...
    [idealMetrics.voltageSatRatio; digitalMetrics.voltageSatRatio], ...
    [idealMetrics.frequencyErrorRatio; digitalMetrics.frequencyErrorRatio], ...
    [idealMetrics.stable; digitalMetrics.stable], ...
    'VariableNames', {'Case','MaxRadius_mm','SteadyRmsRadius_mm','PeakCurrent_A', ...
    'MaxTrackingError_A','PeakVoltage_V','VoltageSatRatio','FrequencyErrorRatio','Stable'});

csvPath = fullfile(resultsDir, "AMB_Radial_2DOF_SensorDigital_Comparison.csv");
writetable(summaryTable, csvPath);

summaryPath = fullfile(resultsDir, "AMB_Radial_2DOF_SensorDigital_Summary.txt");
fid = fopen(summaryPath, "w");
cleanup = onCleanup(@() fclose(fid));
fprintf(fid, "Radial 2-DOF AMB Sensor/Digital-Control Extension Summary\n");
fprintf(fid, "Date: 2026-06-10\n\n");
fprintf(fid, "Sensor assumptions:\n");
fprintf(fid, "  Position noise std: %.6g um\n", sensor_noise_std*1e6);
fprintf(fid, "  Velocity noise std: %.6g mm/s\n", velocity_noise_std*1e3);
fprintf(fid, "  Sensor low-pass tau: %.6g ms\n", sensor_tau*1e3);
fprintf(fid, "  Control sample time: %.6g ms\n", Ts_control*1e3);
fprintf(fid, "  Control delay: %.6g ms\n\n", control_delay*1e3);
fprintf(fid, "Ideal feedback metrics:\n");
writeMetrics(fid, idealMetrics);
fprintf(fid, "\nSensor/digital feedback metrics:\n");
writeMetrics(fid, digitalMetrics);
fprintf(fid, "\nMeasurement error metrics:\n");
fprintf(fid, "  X measurement RMS error: %.6g um\n", measurementMetrics.xErrorRmsUm);
fprintf(fid, "  Y measurement RMS error: %.6g um\n", measurementMetrics.yErrorRmsUm);
fprintf(fid, "  X velocity measurement RMS error: %.6g mm/s\n", measurementMetrics.xdotErrorRmsMms);
fprintf(fid, "  Y velocity measurement RMS error: %.6g mm/s\n", measurementMetrics.ydotErrorRmsMms);
fprintf(fid, "\nConclusion:\n");
if digitalMetrics.stable
    fprintf(fid, "  Sensor/digital feedback case remains stable under current assumptions.\n");
else
    fprintf(fid, "  Sensor/digital feedback case fails current acceptance criteria. Review delay/noise/filter assumptions.\n");
end
clear cleanup;

plotComparison(idealSignals, digitalSignals, resultsDir);

fprintf("\nSensor/digital comparison summary\n");
disp(summaryTable);
fprintf("Comparison CSV: %s\n", csvPath);
fprintf("Summary TXT: %s\n", summaryPath);

function replacePositionFeedback(model, axisName, lowerName, y0, seedName)
    lineHandles = get_param(model + "/" + axisName + " position error", "LineHandles");
    delete_line(lineHandles.Inport(2));
    x0 = 80;
    addMeasurementChain(model, axisName + " measured position", axisName + " position", ...
        axisName + " position error", 2, lowerName + "_measured", ...
        "sensor_noise_std^2", seedName, y0, x0);
end

function replaceVelocityFeedback(model, axisName, lowerName, y0, seedName)
    lineHandles = get_param(model + "/" + axisName + " Kd velocity", "LineHandles");
    delete_line(lineHandles.Inport(1));
    x0 = 80;
    addMeasurementChain(model, axisName + " measured velocity", axisName + " velocity", ...
        axisName + " Kd velocity", 1, lowerName + "dot_measured", ...
        "velocity_noise_std^2", seedName, y0, x0);
end

function addMeasurementChain(model, prefix, sourceBlock, targetBlock, targetPort, variableName, varianceExpr, seedExpr, y0, x0)
    add_block("simulink/Sources/Random Number", model + "/" + prefix + " noise", ...
        "Mean", "0", "Variance", varianceExpr, "Seed", seedExpr, ...
        "SampleTime", "Ts_control", "Position", [x0 y0+55 x0+90 y0+90]);
    add_block("simulink/Math Operations/Sum", model + "/" + prefix + " plus noise", ...
        "Inputs", "++", "Position", [x0+140 y0 x0+175 y0+60]);
    add_block("simulink/Continuous/Transfer Fcn", model + "/" + prefix + " low pass", ...
        "Numerator", "1", "Denominator", "[sensor_tau 1]", ...
        "Position", [x0+230 y0+5 x0+330 y0+55]);
    add_block("simulink/Discrete/Zero-Order Hold", model + "/" + prefix + " ZOH", ...
        "SampleTime", "Ts_control", "Position", [x0+380 y0+5 x0+470 y0+55]);
    add_block("simulink/Continuous/Transport Delay", model + "/" + prefix + " delay", ...
        "DelayTime", "control_delay", "Position", [x0+520 y0+5 x0+625 y0+55]);
    add_block("simulink/Sinks/To Workspace", model + "/" + variableName + "_to_workspace", ...
        "VariableName", variableName, "SaveFormat", "Timeseries", ...
        "Position", [x0+665 y0-45 x0+805 y0-15]);

    add_line(model, sourceBlock + "/1", prefix + " plus noise/1", "autorouting", "on");
    add_line(model, prefix + " noise/1", prefix + " plus noise/2", "autorouting", "on");
    add_line(model, prefix + " plus noise/1", prefix + " low pass/1", "autorouting", "on");
    add_line(model, prefix + " low pass/1", prefix + " ZOH/1", "autorouting", "on");
    add_line(model, prefix + " ZOH/1", prefix + " delay/1", "autorouting", "on");
    add_line(model, prefix + " delay/1", targetBlock + "/" + string(targetPort), "autorouting", "on");
    add_line(model, prefix + " delay/1", variableName + "_to_workspace/1", "autorouting", "on");
end

function signals = readSignals(simOut)
    x = getSignal(simOut, "x_radial"); y = getSignal(simOut, "y_radial");
    xd = getSignal(simOut, "xdot_radial"); yd = getSignal(simOut, "ydot_radial");
    ixr = getSignal(simOut, "ix_ref"); iyr = getSignal(simOut, "iy_ref");
    ixa = getSignal(simOut, "ix_actual"); iya = getSignal(simOut, "iy_actual");
    ux = getSignal(simOut, "ux_amp"); uy = getSignal(simOut, "uy_amp");
    r = getSignal(simOut, "radius_radial");

    signals.t = x.Time(:);
    signals.x = squeeze(x.Data); signals.y = squeeze(y.Data);
    signals.xdot = squeeze(xd.Data); signals.ydot = squeeze(yd.Data);
    signals.ixRef = squeeze(ixr.Data); signals.iyRef = squeeze(iyr.Data);
    signals.ixActual = squeeze(ixa.Data); signals.iyActual = squeeze(iya.Data);
    signals.ux = squeeze(ux.Data); signals.uy = squeeze(uy.Data);
    signals.r = squeeze(r.Data);
    signals.steady = signals.t >= signals.t(end)-0.2;

    signals.hasMeasured = false;
    try
        xm = getSignal(simOut, "x_measured"); ym = getSignal(simOut, "y_measured");
        xdm = getSignal(simOut, "xdot_measured"); ydm = getSignal(simOut, "ydot_measured");
        signals.xMeasured = squeeze(xm.Data); signals.yMeasured = squeeze(ym.Data);
        signals.xdotMeasured = squeeze(xdm.Data); signals.ydotMeasured = squeeze(ydm.Data);
        signals.hasMeasured = true;
    catch
        signals.xMeasured = signals.x; signals.yMeasured = signals.y;
        signals.xdotMeasured = signals.xdot; signals.ydotMeasured = signals.ydot;
    end
end

function metrics = calculateMetrics(s, warningRadius, irMax, Udc, rotationFrequency, tStop)
    metrics.maxRadiusMm = max(s.r)*1e3;
    metrics.steadyRmsRadiusMm = sqrt(mean(s.r(s.steady).^2))*1e3;
    metrics.peakCurrentActualA = max([abs(s.ixActual); abs(s.iyActual)]);
    metrics.maxTrackingErrorA = max([abs(s.ixRef-s.ixActual); abs(s.iyRef-s.iyActual)]);
    metrics.peakVoltageV = max([abs(s.ux); abs(s.uy)]);
    metrics.voltageSatRatio = mean((abs(s.ux)>=0.999*Udc)|(abs(s.uy)>=0.999*Udc));
    metrics.currentRefSatRatio = mean((abs(s.ixRef)>=0.999*irMax)|(abs(s.iyRef)>=0.999*irMax));

    ts = s.t(s.steady);
    xs = s.x(s.steady)-mean(s.x(s.steady));
    fs = 1/median(diff(ts));
    n = numel(xs);
    f = (0:n-1)'*fs/n;
    a = abs(fft(xs));
    if ~isnan(rotationFrequency)
        mask = f >= 0.5*rotationFrequency & f <= 1.5*rotationFrequency;
    else
        mask = f>0 & f<=fs/2;
    end
    fp = f(mask); ap = a(mask);
    [~, idx] = max(ap);
    metrics.dominantFrequencyHz = fp(idx);
    metrics.frequencyErrorRatio = abs(metrics.dominantFrequencyHz-rotationFrequency)/rotationFrequency;
    metrics.stable = metrics.maxRadiusMm < warningRadius*1e3 && ...
        metrics.steadyRmsRadiusMm < 0.01 && ...
        metrics.voltageSatRatio < 0.05 && metrics.currentRefSatRatio < 0.05;
end

function measurementMetrics = calculateMeasurementMetrics(s)
    measurementMetrics.xErrorRmsUm = sqrt(mean((s.xMeasured-s.x).^2))*1e6;
    measurementMetrics.yErrorRmsUm = sqrt(mean((s.yMeasured-s.y).^2))*1e6;
    measurementMetrics.xdotErrorRmsMms = sqrt(mean((s.xdotMeasured-s.xdot).^2))*1e3;
    measurementMetrics.ydotErrorRmsMms = sqrt(mean((s.ydotMeasured-s.ydot).^2))*1e3;
end

function writeMetrics(fid, m)
    fprintf(fid, "  Maximum radius: %.9g mm\n", m.maxRadiusMm);
    fprintf(fid, "  Steady RMS radius: %.9g mm\n", m.steadyRmsRadiusMm);
    fprintf(fid, "  Peak actual current: %.9g A\n", m.peakCurrentActualA);
    fprintf(fid, "  Maximum current tracking error: %.9g A\n", m.maxTrackingErrorA);
    fprintf(fid, "  Peak amplifier voltage: %.9g V\n", m.peakVoltageV);
    fprintf(fid, "  Voltage saturation ratio: %.9g %%\n", m.voltageSatRatio*100);
    fprintf(fid, "  Current reference saturation ratio: %.9g %%\n", m.currentRefSatRatio*100);
    fprintf(fid, "  Dominant frequency: %.9g Hz\n", m.dominantFrequencyHz);
    fprintf(fid, "  Frequency error ratio: %.9g %%\n", m.frequencyErrorRatio*100);
    fprintf(fid, "  Stable: %d\n", m.stable);
end

function plotComparison(idealSignals, digitalSignals, resultsDir)
    figure("Name", "Radial 2DOF AMB sensor/digital-control comparison", "Color", "w");
    tiledlayout(3, 2, "TileSpacing", "compact", "Padding", "compact");

    nexttile;
    plot(idealSignals.t, idealSignals.x*1e3, "LineWidth", 1.0); hold on;
    plot(digitalSignals.t, digitalSignals.x*1e3, "LineWidth", 1.0);
    plot(digitalSignals.t, digitalSignals.xMeasured*1e3, "--", "LineWidth", 0.8);
    grid on; xlabel("Time / s"); ylabel("x / mm");
    title("X displacement and measured feedback"); legend("ideal true x","digital true x","measured x");

    nexttile;
    plot(idealSignals.t, idealSignals.y*1e3, "LineWidth", 1.0); hold on;
    plot(digitalSignals.t, digitalSignals.y*1e3, "LineWidth", 1.0);
    plot(digitalSignals.t, digitalSignals.yMeasured*1e3, "--", "LineWidth", 0.8);
    grid on; xlabel("Time / s"); ylabel("y / mm");
    title("Y displacement and measured feedback"); legend("ideal true y","digital true y","measured y");

    nexttile;
    plot(idealSignals.x(idealSignals.steady)*1e3, idealSignals.y(idealSignals.steady)*1e3, "LineWidth", 1.0); hold on;
    plot(digitalSignals.x(digitalSignals.steady)*1e3, digitalSignals.y(digitalSignals.steady)*1e3, "LineWidth", 1.0);
    axis equal; grid on; xlabel("x / mm"); ylabel("y / mm");
    title("Steady orbit"); legend("ideal","sensor/digital");

    nexttile;
    plot(idealSignals.t, idealSignals.r*1e3, "LineWidth", 1.0); hold on;
    plot(digitalSignals.t, digitalSignals.r*1e3, "LineWidth", 1.0);
    grid on; xlabel("Time / s"); ylabel("radius / mm");
    title("Radial displacement magnitude"); legend("ideal","sensor/digital");

    nexttile;
    plot(idealSignals.t, idealSignals.ixActual, "LineWidth", 1.0); hold on;
    plot(digitalSignals.t, digitalSignals.ixActual, "LineWidth", 1.0);
    grid on; xlabel("Time / s"); ylabel("current / A");
    title("X actual current"); legend("ideal","sensor/digital");

    nexttile;
    plot(idealSignals.t, idealSignals.ux, "LineWidth", 1.0); hold on;
    plot(digitalSignals.t, digitalSignals.ux, "LineWidth", 1.0);
    grid on; xlabel("Time / s"); ylabel("voltage / V");
    title("X amplifier voltage"); legend("ideal","sensor/digital");

    pngPath = fullfile(resultsDir, "AMB_Radial_2DOF_SensorDigital_Comparison.png");
    svgPath = fullfile(resultsDir, "AMB_Radial_2DOF_SensorDigital_Comparison.svg");
    print(gcf, pngPath, "-dpng", "-r180");
    print(gcf, svgPath, "-dsvg");
    fprintf("Comparison figure PNG: %s\n", pngPath);
    fprintf("Comparison figure SVG: %s\n", svgPath);
end

function sig = getSignal(simOut, name)
    try
        sig = simOut.get(name);
    catch
        sig = evalin("base", name);
    end
end
