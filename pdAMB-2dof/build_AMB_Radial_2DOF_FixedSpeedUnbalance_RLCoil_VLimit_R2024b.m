% build_AMB_Radial_2DOF_FixedSpeedUnbalance_RLCoil_VLimit_R2024b.m
% Step 4 radial AMB model: fixed-speed rotating unbalance with X/Y inner
% current PI loops, R-L coil dynamics, and power-amplifier voltage limits.

clear; clc;

baseModel = "AMB_Radial_2DOF_FixedSpeedUnbalance_R2024b";
model = "AMB_Radial_2DOF_FixedSpeedUnbalance_RLCoil_VLimit_R2024b";
slxFile = model + ".slx";

if ~isfile(baseModel + ".slx")
    error("Base model not found. Run build_AMB_Radial_2DOF_FixedSpeedUnbalance_R2024b.m first.");
end
if bdIsLoaded(baseModel), close_system(baseModel, 0); end
if bdIsLoaded(model), close_system(model, 0); end
if isfile(slxFile), delete(slxFile); end

%% Mechanical, magnetic, and outer-loop parameters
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

x_ref = 0; y_ref = 0;
x_init = 0; y_init = 0;
xdot_init = 0; ydot_init = 0;
warning_radius = 0.30e-3;
backup_clearance = 0.45e-3;
acceptance_radius = 0.95 * backup_clearance;

%% Fixed-speed unbalance parameters
speed_rpm = 13000;
omega = speed_rpm * 2*pi/60;
rotation_frequency = speed_rpm / 60;
unbalance_gmm = 882;
unbalance_kgm = unbalance_gmm * 1e-6;
unbalance_force_amplitude = unbalance_kgm * omega^2;
phase0 = 0;

%% X/Y coil and power-amplifier parameters
R_coil = 1.0;              % ohm
L_coil = 20e-3;            % H
Udc = 120;                 % V
i_actual0 = 0;             % A
Kp_cur = 80;               % V/A
Ki_cur = 3000;             % V/(A*s)
u_int_max = Udc;
ierr_int_limit = u_int_max / Ki_cur;
t_stop = 0.5;

parameterNames = [
    "m", "gr0", "ir0", "ir_max", "Fr_peak", "Kr", "gap_reg", ...
    "Kp_r", "Ki_r", "Kd_r", "i_int_max", "e_int_limit", ...
    "x_ref", "y_ref", "x_init", "y_init", "xdot_init", "ydot_init", ...
    "warning_radius", "backup_clearance", "acceptance_radius", ...
    "speed_rpm", "omega", "rotation_frequency", "unbalance_gmm", ...
    "unbalance_kgm", "unbalance_force_amplitude", "phase0", ...
    "R_coil", "L_coil", "Udc", "i_actual0", "Kp_cur", "Ki_cur", ...
    "u_int_max", "ierr_int_limit"
    ];
for parameterName = parameterNames
    assignin("base", parameterName, eval(parameterName));
end

%% Derive the electrical-dynamics model
load_system(baseModel);
save_system(baseModel, slxFile);
close_system(baseModel, 0);
load_system(model);

set_param(model, "StopTime", num2str(t_stop), "Solver", "ode15s", ...
    "RelTol", "1e-5", "AbsTol", "1e-8", "MaxStep", "2e-5", ...
    "SaveOutput", "on", "ReturnWorkspaceOutputs", "on");

axisNames = ["X", "Y"];
axisLower = ["x", "y"];
rowBase = [825, 1085];
responsePorts = [3, 4];

for axisIndex = 1:2
    axisName = axisNames(axisIndex);
    lowerName = axisLower(axisIndex);
    y0 = rowBase(axisIndex);

    % Remove ideal-current-source branches, then retain the saturated outer
    % current command as the reference input to the new inner loop.
    lineHandles = get_param(model + "/" + axisName + " current saturation", "LineHandles");
    delete_line(lineHandles.Outport);
    set_param(model + "/i" + lowerName + "_to_workspace", ...
        "VariableName", "i" + lowerName + "_ref");

    add_block("simulink/Math Operations/Sum", model + "/" + axisName + " current tracking error", ...
        "Inputs", "+-", "Position", [80 y0 115 y0+45]);
    add_block("simulink/Math Operations/Gain", model + "/" + axisName + " current P voltage", ...
        "Gain", "Kp_cur", "Position", [155 y0-25 235 y0+15]);
    add_block("simulink/Continuous/Integrator", model + "/" + axisName + " current error integral", ...
        "InitialCondition", "0", "LimitOutput", "on", ...
        "UpperSaturationLimit", "ierr_int_limit", ...
        "LowerSaturationLimit", "-ierr_int_limit", ...
        "Position", [155 y0+45 200 y0+90]);
    add_block("simulink/Math Operations/Gain", model + "/" + axisName + " current I voltage", ...
        "Gain", "Ki_cur", "Position", [245 y0+45 325 y0+90]);
    add_block("simulink/Math Operations/Sum", model + "/" + axisName + " voltage command", ...
        "Inputs", "++", "Position", [365 y0 400 y0+55]);
    add_block("simulink/Discontinuities/Saturation", model + "/" + axisName + " amplifier voltage limit", ...
        "UpperLimit", "Udc", "LowerLimit", "-Udc", ...
        "Position", [445 y0 540 y0+55]);
    add_block("simulink/Math Operations/Gain", model + "/" + axisName + " coil resistance", ...
        "Gain", "R_coil", "Position", [445 y0+85 535 y0+125]);
    add_block("simulink/Math Operations/Sum", model + "/" + axisName + " coil voltage balance", ...
        "Inputs", "+-", "Position", [585 y0 620 y0+55]);
    add_block("simulink/Math Operations/Gain", model + "/" + axisName + " 1 over L", ...
        "Gain", "1/L_coil", "Position", [665 y0 735 y0+55]);
    add_block("simulink/Continuous/Integrator", model + "/" + axisName + " actual current", ...
        "InitialCondition", "i_actual0", "Position", [780 y0 830 y0+55]);

    add_block("simulink/Sinks/To Workspace", model + "/i" + lowerName + "_actual_to_workspace", ...
        "VariableName", "i" + lowerName + "_actual", "SaveFormat", "Timeseries", ...
        "Position", [875 y0-15 1000 y0+15]);
    add_block("simulink/Sinks/To Workspace", model + "/u" + lowerName + "_amp_to_workspace", ...
        "VariableName", "u" + lowerName + "_amp", "SaveFormat", "Timeseries", ...
        "Position", [445 y0-55 560 y0-25]);

    add_line(model, axisName + " current saturation/1", axisName + " current tracking error/1", "autorouting", "on");
    add_line(model, axisName + " current saturation/1", "i" + lowerName + "_to_workspace/1", "autorouting", "on");
    add_line(model, axisName + " actual current/1", axisName + " current tracking error/2", "autorouting", "on");
    add_line(model, axisName + " current tracking error/1", axisName + " current P voltage/1", "autorouting", "on");
    add_line(model, axisName + " current P voltage/1", axisName + " voltage command/1", "autorouting", "on");
    add_line(model, axisName + " current tracking error/1", axisName + " current error integral/1", "autorouting", "on");
    add_line(model, axisName + " current error integral/1", axisName + " current I voltage/1", "autorouting", "on");
    add_line(model, axisName + " current I voltage/1", axisName + " voltage command/2", "autorouting", "on");
    add_line(model, axisName + " voltage command/1", axisName + " amplifier voltage limit/1", "autorouting", "on");
    add_line(model, axisName + " amplifier voltage limit/1", axisName + " coil voltage balance/1", "autorouting", "on");
    add_line(model, axisName + " actual current/1", axisName + " coil resistance/1", "autorouting", "on");
    add_line(model, axisName + " coil resistance/1", axisName + " coil voltage balance/2", "autorouting", "on");
    add_line(model, axisName + " coil voltage balance/1", axisName + " 1 over L/1", "autorouting", "on");
    add_line(model, axisName + " 1 over L/1", axisName + " actual current/1", "autorouting", "on");
    add_line(model, axisName + " actual current/1", axisName + " mux current position/1", "autorouting", "on");
    add_line(model, axisName + " actual current/1", "i" + lowerName + "_actual_to_workspace/1", "autorouting", "on");
    add_line(model, axisName + " actual current/1", "Response mux/" + string(responsePorts(axisIndex)), "autorouting", "on");
    add_line(model, axisName + " amplifier voltage limit/1", "u" + lowerName + "_amp_to_workspace/1", "autorouting", "on");
end

annotationText = strjoin([
    "Radial 2-DOF AMB - Step 4: fixed-speed unbalance with electrical dynamics"
    "Outer X/Y position PID; inner X/Y current PI"
    "Coil: L*di/dt = u_amp - R*i; power amplifier limited to +/-Udc"
    "Baseline: R = " + string(R_coil) + " ohm, L = " + string(L_coil*1e3) + " mH, Udc = " + string(Udc) + " V"
    "Speed = " + string(speed_rpm) + " rpm; residual unbalance = " + string(unbalance_gmm) + " g*mm"
    "No gyroscopic effect, bending mode, or backup-bearing contact"
    ], newline);
annotationHandles = find_system(model, "FindAll", "on", "Type", "annotation");
if ~isempty(annotationHandles), set_param(annotationHandles(1), "Text", annotationText); end

save_system(model, slxFile);
fprintf("Created %s\n", slxFile);

%% Baseline simulation and acceptance checks
simOut = sim(model);
signals = readSignals(simOut);
metrics = calculateMetrics(signals, warning_radius, ir_max, Udc, rotation_frequency);

figure("Name", "Radial AMB Step 4 electrical dynamics", "Color", "w");
subplot(3,2,1); plot(signals.t, signals.x*1e3, signals.t, signals.y*1e3); grid on;
ylabel("Position / mm"); title("X/Y displacement"); legend("x","y");
subplot(3,2,2); plot(signals.x(signals.steady)*1e3, signals.y(signals.steady)*1e3);
axis equal; grid on; xlabel("x / mm"); ylabel("y / mm"); title("Steady orbit");
subplot(3,2,3); plot(signals.t, signals.ixRef, signals.t, signals.ixActual); grid on;
ylabel("Current / A"); title("X current tracking"); legend("reference","actual");
subplot(3,2,4); plot(signals.t, signals.ux, signals.t, signals.uy); grid on;
ylabel("Voltage / V"); title("Amplifier voltage"); legend("ux","uy");
subplot(3,2,5); plot(signals.t, signals.r*1e3); grid on;
ylabel("Radius / mm"); xlabel("Time / s"); title("Radial displacement");
subplot(3,2,6); plot(signals.t, signals.Fx/1e3, signals.t, signals.Fy/1e3); grid on;
ylabel("Force / kN"); xlabel("Time / s"); title("AMB force"); legend("Fx","Fy");

fprintf("\nStep 4 baseline acceptance results\n");
fprintf("Maximum radius = %.6g mm; warning limit = %.6g mm\n", metrics.maxRadiusMm, warning_radius*1e3);
fprintf("Steady RMS radius = %.6g mm\n", metrics.steadyRmsRadiusMm);
fprintf("Peak current reference/actual = %.6g / %.6g A\n", metrics.peakCurrentRefA, metrics.peakCurrentActualA);
fprintf("Maximum current tracking error = %.6g A\n", metrics.maxTrackingErrorA);
fprintf("Peak amplifier voltage = %.6g V; voltage saturation ratio = %.6g %%\n", metrics.peakVoltageV, metrics.voltageSatRatio*100);
fprintf("Dominant response frequency = %.6g Hz; rotation frequency = %.6g Hz\n", metrics.dominantFrequencyHz, rotation_frequency);
fprintf("Overall Step 4 baseline pass = %d\n", metrics.stable);

function signals = readSignals(simOut)
    x = getSignal(simOut, "x_radial"); y = getSignal(simOut, "y_radial");
    ixr = getSignal(simOut, "ix_ref"); iyr = getSignal(simOut, "iy_ref");
    ixa = getSignal(simOut, "ix_actual"); iya = getSignal(simOut, "iy_actual");
    ux = getSignal(simOut, "ux_amp"); uy = getSignal(simOut, "uy_amp");
    Fx = getSignal(simOut, "Fx_AMB"); Fy = getSignal(simOut, "Fy_AMB");
    r = getSignal(simOut, "radius_radial");
    signals.t = x.Time(:); signals.x = squeeze(x.Data); signals.y = squeeze(y.Data);
    signals.ixRef = squeeze(ixr.Data); signals.iyRef = squeeze(iyr.Data);
    signals.ixActual = squeeze(ixa.Data); signals.iyActual = squeeze(iya.Data);
    signals.ux = squeeze(ux.Data); signals.uy = squeeze(uy.Data);
    signals.Fx = squeeze(Fx.Data); signals.Fy = squeeze(Fy.Data); signals.r = squeeze(r.Data);
    signals.steady = signals.t >= signals.t(end)-0.2;
end

function metrics = calculateMetrics(s, warningRadius, currentLimit, voltageLimit, rotationFrequency)
    metrics.maxRadiusMm = max(s.r)*1e3;
    metrics.steadyRmsRadiusMm = sqrt(mean(s.r(s.steady).^2))*1e3;
    metrics.peakCurrentRefA = max([abs(s.ixRef); abs(s.iyRef)]);
    metrics.peakCurrentActualA = max([abs(s.ixActual); abs(s.iyActual)]);
    metrics.maxTrackingErrorA = max([abs(s.ixRef-s.ixActual); abs(s.iyRef-s.iyActual)]);
    metrics.peakVoltageV = max([abs(s.ux); abs(s.uy)]);
    metrics.voltageSatRatio = mean((abs(s.ux)>=0.999*voltageLimit)|(abs(s.uy)>=0.999*voltageLimit));
    metrics.currentRefSatRatio = mean((abs(s.ixRef)>=0.999*currentLimit)|(abs(s.iyRef)>=0.999*currentLimit));
    ts = s.t(s.steady); xs = s.x(s.steady)-mean(s.x(s.steady));
    fs = 1/median(diff(ts)); n = numel(xs); f = (0:n-1)'*fs/n; a = abs(fft(xs));
    mask = f>0 & f<=fs/2; fp=f(mask); ap=a(mask); [~,k]=max(ap);
    metrics.dominantFrequencyHz = fp(k);
    frequencyError = abs(metrics.dominantFrequencyHz-rotationFrequency)/rotationFrequency;
    metrics.stable = metrics.maxRadiusMm < warningRadius*1e3 && ...
        metrics.voltageSatRatio < 0.05 && metrics.currentRefSatRatio < 0.05 && frequencyError < 0.02;
end

function sig = getSignal(simOut, name)
    try, sig = simOut.get(name); catch, sig = evalin("base", name); end
end
