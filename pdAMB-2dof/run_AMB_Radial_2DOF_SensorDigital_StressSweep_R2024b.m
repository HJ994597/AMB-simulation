% run_AMB_Radial_2DOF_SensorDigital_StressSweep_R2024b.m
% Radial 2-DOF AMB sensor/digital-control stress sweep.
%
% Purpose:
%   Push sensor noise, sampling time, control delay, and filter time
%   constant beyond the previous acceptable grid to identify practical
%   digital-control boundary trends.
%
% Base model:
%   AMB_Radial_2DOF_SensorDigital_R2024b.slx
%
% Stress variables:
%   position sensor noise std: 10 / 20 / 50 um
%   sensor low-pass time constant: 0.1 / 1 / 5 ms
%   digital control sample time: 1 / 2 / 5 ms
%   computation/communication delay: 1 / 2 / 5 ms

clear; clc;

model = "AMB_Radial_2DOF_SensorDigital_R2024b";
modelFile = model + ".slx";
if ~isfile(modelFile)
    run("build_AMB_Radial_2DOF_SensorDigital_R2024b.m");
end
if ~bdIsLoaded(model)
    load_system(model);
end

%% Fixed plant/controller parameters
m = 1200;
gr0 = 0.8e-3;
ir0 = 10;
ir_max = 9;
Fr_peak = 6e3;
Kr = Fr_peak * gr0^2 / (ir0 + ir_max)^2;
gap_reg = 0.15 * gr0;

Kp_r = 2.5e4;
Ki_r = 2.0e5;
Kd_r = 250;
i_int_max = 1.0;
e_int_limit = i_int_max / Ki_r;

x_ref = 0; y_ref = 0;
x_init = 0; y_init = 0;
xdot_init = 0; ydot_init = 0;
warning_radius = 0.30e-3;
steady_rms_limit_mm = 0.010;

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

%% Stress sweep definition
noiseStdList = [10e-6 20e-6 50e-6];
sensorTauList = [0.1e-3 1e-3 5e-3];
sampleTimeList = [1e-3 2e-3 5e-3];
delayList = [1e-3 2e-3 5e-3];
velocityNoiseScale = 10; % velocity_noise_std = position_noise_std * scale, m/s

resultsDir = fullfile(pwd, "results", "sensor_digital_stress_sweep");
if ~exist(resultsDir, "dir")
    mkdir(resultsDir);
end

totalCases = numel(noiseStdList)*numel(sensorTauList)*numel(sampleTimeList)*numel(delayList);
results(totalCases,1) = emptyResult();
caseId = 0;

fprintf("Running %d sensor/digital-control stress cases ...\n", totalCases);

for sensor_noise_std = noiseStdList
    velocity_noise_std = sensor_noise_std * velocityNoiseScale;
    for sensor_tau = sensorTauList
        for Ts_control = sampleTimeList
            for control_delay = delayList
                caseId = caseId + 1;

                noise_seed_x = 3101 + caseId;
                noise_seed_y = 3201 + caseId;
                noise_seed_xdot = 4101 + caseId;
                noise_seed_ydot = 4201 + caseId;

                fprintf("Case %02d/%02d: noise=%.3g um, tau=%.3g ms, Ts=%.3g ms, delay=%.3g ms ... ", ...
                    caseId, totalCases, sensor_noise_std*1e6, sensor_tau*1e3, Ts_control*1e3, control_delay*1e3);

                try
                    simIn = Simulink.SimulationInput(model);
                    simIn = simIn.setModelParameter("StopTime", num2str(t_stop));
                    variables = {
                        "m", m; "gr0", gr0; "ir0", ir0; "ir_max", ir_max; "Kr", Kr; "gap_reg", gap_reg;
                        "Kp_r", Kp_r; "Ki_r", Ki_r; "Kd_r", Kd_r; "e_int_limit", e_int_limit;
                        "x_ref", x_ref; "y_ref", y_ref; "x_init", x_init; "y_init", y_init;
                        "xdot_init", xdot_init; "ydot_init", ydot_init;
                        "speed_rpm", speed_rpm; "omega", omega; "rotation_frequency", rotation_frequency;
                        "unbalance_gmm", unbalance_gmm; "unbalance_kgm", unbalance_kgm;
                        "unbalance_force_amplitude", unbalance_force_amplitude; "phase0", phase0;
                        "R_coil", R_coil; "L_coil", L_coil; "Udc", Udc; "i_actual0", i_actual0;
                        "Kp_cur", Kp_cur; "Ki_cur", Ki_cur; "u_int_max", u_int_max;
                        "ierr_int_limit", ierr_int_limit;
                        "sensor_noise_std", sensor_noise_std; "velocity_noise_std", velocity_noise_std;
                        "sensor_tau", sensor_tau; "Ts_control", Ts_control; "control_delay", control_delay;
                        "noise_seed_x", noise_seed_x; "noise_seed_y", noise_seed_y;
                        "noise_seed_xdot", noise_seed_xdot; "noise_seed_ydot", noise_seed_ydot
                        };
                    for k = 1:size(variables,1)
                        simIn = simIn.setVariable(variables{k,1}, variables{k,2});
                    end
                    simOut = sim(simIn);
                    signals = readSignals(simOut);
                    metrics = calculateMetrics(signals, warning_radius, steady_rms_limit_mm, ir_max, Udc);
                    failureReason = classifyFailure(metrics, warning_radius*1e3, steady_rms_limit_mm);
                    fprintf("stable=%d, maxR=%.6g mm, rms=%.6g mm, peakV=%.6g V, Vsat=%.3g %%\n", ...
                        metrics.stable, metrics.maxRadiusMm, metrics.steadyRmsRadiusMm, metrics.peakVoltageV, metrics.voltageSatRatio*100);
                catch ME
                    metrics = failedMetrics();
                    failureReason = "sim_error: " + string(ME.message);
                    fprintf("failed\n");
                end

                results(caseId) = struct( ...
                    "Case_ID", caseId, ...
                    "PositionNoise_um", sensor_noise_std*1e6, ...
                    "VelocityNoise_mms", velocity_noise_std*1e3, ...
                    "SensorTau_ms", sensor_tau*1e3, ...
                    "SampleTime_ms", Ts_control*1e3, ...
                    "ControlDelay_ms", control_delay*1e3, ...
                    "MaxRadius_mm", metrics.maxRadiusMm, ...
                    "SteadyRmsRadius_mm", metrics.steadyRmsRadiusMm, ...
                    "PeakCurrent_A", metrics.peakCurrentActualA, ...
                    "MaxTrackingError_A", metrics.maxTrackingErrorA, ...
                    "PeakVoltage_V", metrics.peakVoltageV, ...
                    "VoltageSatRatio", metrics.voltageSatRatio, ...
                    "CurrentRefSatRatio", metrics.currentRefSatRatio, ...
                    "Stable", metrics.stable, ...
                    "FailureReason", failureReason);
            end
        end
    end
end

sweepResults = struct2table(results);
csvPath = fullfile(resultsDir, "AMB_Radial_2DOF_SensorDigital_StressSweep_Results.csv");
writetable(sweepResults, csvPath);

summaryPath = fullfile(resultsDir, "AMB_Radial_2DOF_SensorDigital_StressSweep_Summary.txt");
writeSummary(summaryPath, sweepResults, warning_radius*1e3, steady_rms_limit_mm);
plotSummary(sweepResults, resultsDir);

fprintf("\nStress sweep completed.\n");
fprintf("Stable cases: %d / %d\n", nnz(sweepResults.Stable), height(sweepResults));
fprintf("CSV results: %s\n", csvPath);
fprintf("Summary: %s\n", summaryPath);

assignin("base", "sensorDigitalStressSweepResults", sweepResults);

function signals = readSignals(simOut)
    x = getSignal(simOut, "x_radial"); y = getSignal(simOut, "y_radial");
    ixr = getSignal(simOut, "ix_ref"); iyr = getSignal(simOut, "iy_ref");
    ixa = getSignal(simOut, "ix_actual"); iya = getSignal(simOut, "iy_actual");
    ux = getSignal(simOut, "ux_amp"); uy = getSignal(simOut, "uy_amp");
    r = getSignal(simOut, "radius_radial");
    signals.t = x.Time(:);
    signals.x = squeeze(x.Data); signals.y = squeeze(y.Data);
    signals.ixRef = squeeze(ixr.Data); signals.iyRef = squeeze(iyr.Data);
    signals.ixActual = squeeze(ixa.Data); signals.iyActual = squeeze(iya.Data);
    signals.ux = squeeze(ux.Data); signals.uy = squeeze(uy.Data);
    signals.r = squeeze(r.Data);
    signals.steady = signals.t >= signals.t(end)-0.2;
end

function metrics = calculateMetrics(s, warningRadius, steadyRmsLimitMm, irMax, Udc)
    metrics.maxRadiusMm = max(s.r)*1e3;
    metrics.steadyRmsRadiusMm = sqrt(mean(s.r(s.steady).^2))*1e3;
    metrics.peakCurrentActualA = max([abs(s.ixActual); abs(s.iyActual)]);
    metrics.maxTrackingErrorA = max([abs(s.ixRef-s.ixActual); abs(s.iyRef-s.iyActual)]);
    metrics.peakVoltageV = max([abs(s.ux); abs(s.uy)]);
    metrics.voltageSatRatio = mean((abs(s.ux)>=0.999*Udc)|(abs(s.uy)>=0.999*Udc));
    metrics.currentRefSatRatio = mean((abs(s.ixRef)>=0.999*irMax)|(abs(s.iyRef)>=0.999*irMax));
    metrics.stable = metrics.maxRadiusMm < warningRadius*1e3 && ...
        metrics.steadyRmsRadiusMm < steadyRmsLimitMm && ...
        metrics.voltageSatRatio < 0.05 && metrics.currentRefSatRatio < 0.05;
end

function reason = classifyFailure(m, maxRadiusLimitMm, steadyRmsLimitMm)
    reasons = strings(0);
    if isnan(m.maxRadiusMm)
        reason = "sim_error";
        return;
    end
    if m.maxRadiusMm >= maxRadiusLimitMm
        reasons(end+1) = "max_radius";
    end
    if m.steadyRmsRadiusMm >= steadyRmsLimitMm
        reasons(end+1) = "steady_rms";
    end
    if m.voltageSatRatio >= 0.05
        reasons(end+1) = "voltage_saturation";
    end
    if m.currentRefSatRatio >= 0.05
        reasons(end+1) = "current_ref_saturation";
    end
    if isempty(reasons)
        reason = "";
    else
        reason = strjoin(reasons, ";");
    end
end

function r = emptyResult()
    r = struct("Case_ID",NaN,"PositionNoise_um",NaN,"VelocityNoise_mms",NaN, ...
        "SensorTau_ms",NaN,"SampleTime_ms",NaN,"ControlDelay_ms",NaN, ...
        "MaxRadius_mm",NaN,"SteadyRmsRadius_mm",NaN,"PeakCurrent_A",NaN, ...
        "MaxTrackingError_A",NaN,"PeakVoltage_V",NaN,"VoltageSatRatio",NaN, ...
        "CurrentRefSatRatio",NaN,"Stable",false,"FailureReason","");
end

function m = failedMetrics()
    m = struct("maxRadiusMm",NaN,"steadyRmsRadiusMm",NaN,"peakCurrentActualA",NaN, ...
        "maxTrackingErrorA",NaN,"peakVoltageV",NaN,"voltageSatRatio",NaN, ...
        "currentRefSatRatio",NaN,"stable",false);
end

function writeSummary(path, T, warningRadiusMm, steadyRmsLimitMm)
    fid = fopen(path, "w");
    cleanup = onCleanup(@() fclose(fid));
    fprintf(fid, "Radial 2-DOF AMB Sensor/Digital-Control Stress Sweep Summary\n");
    fprintf(fid, "Date: 2026-06-10\n\n");
    fprintf(fid, "Acceptance: max radius < %.3f mm, steady RMS radius < %.3f mm, voltage/current saturation ratio < 5%%.\n\n", ...
        warningRadiusMm, steadyRmsLimitMm);
    fprintf(fid, "Total cases: %d\n", height(T));
    fprintf(fid, "Stable cases: %d\n", nnz(T.Stable));
    fprintf(fid, "Failed cases: %d\n\n", nnz(~T.Stable));

    stableRows = T(T.Stable, :);
    if ~isempty(stableRows)
        fprintf(fid, "Stable envelope in this stress grid:\n");
        fprintf(fid, "  max stable position noise std: %.6g um\n", max(stableRows.PositionNoise_um));
        fprintf(fid, "  max stable sensor low-pass tau: %.6g ms\n", max(stableRows.SensorTau_ms));
        fprintf(fid, "  max stable sample time: %.6g ms\n", max(stableRows.SampleTime_ms));
        fprintf(fid, "  max stable control delay: %.6g ms\n\n", max(stableRows.ControlDelay_ms));
    end

    [~, idx] = max(T.MaxRadius_mm);
    fprintf(fid, "Worst maximum radius case:\n");
    writeRow(fid, T(idx, :));
    [~, idx] = max(T.SteadyRmsRadius_mm);
    fprintf(fid, "\nWorst steady RMS radius case:\n");
    writeRow(fid, T(idx, :));
    [~, idx] = max(T.VoltageSatRatio);
    fprintf(fid, "\nWorst voltage saturation ratio case:\n");
    writeRow(fid, T(idx, :));
    [~, idx] = max(T.PeakVoltage_V);
    fprintf(fid, "\nWorst peak voltage case:\n");
    writeRow(fid, T(idx, :));

    if any(~T.Stable)
        fprintf(fid, "\nFailed cases:\n");
        failedRows = T(~T.Stable, :);
        for k = 1:height(failedRows)
            writeRow(fid, failedRows(k, :));
        end
    end
end

function writeRow(fid, row)
    names = row.Properties.VariableNames;
    for k = 1:numel(names)
        value = row.(names{k});
        if isstring(value)
            fprintf(fid, "  %s: %s\n", names{k}, value);
        elseif islogical(value)
            fprintf(fid, "  %s: %d\n", names{k}, value);
        elseif isnumeric(value)
            fprintf(fid, "  %s: %.12g\n", names{k}, value);
        else
            fprintf(fid, "  %s: %s\n", names{k}, string(value));
        end
    end
end

function plotSummary(T, resultsDir)
    figure("Name", "Radial 2DOF sensor/digital stress sweep", "Color", "w");
    tiledlayout(2, 2, "TileSpacing", "compact", "Padding", "compact");

    nexttile;
    scatter(T.SampleTime_ms + T.ControlDelay_ms, T.MaxRadius_mm, 52, T.PositionNoise_um, "filled");
    grid on; colorbar;
    xlabel("Sample time + delay / ms"); ylabel("Max radius / mm");
    title("Radius versus digital latency");

    nexttile;
    scatter(T.SampleTime_ms, T.VoltageSatRatio*100, 52, T.PositionNoise_um, "filled");
    grid on; colorbar;
    xlabel("Sample time / ms"); ylabel("Voltage saturation ratio / %");
    title("Voltage saturation trend");

    nexttile;
    scatter(T.SensorTau_ms, T.SteadyRmsRadius_mm, 52, T.SampleTime_ms, "filled");
    grid on; colorbar;
    xlabel("Sensor tau / ms"); ylabel("Steady RMS radius / mm");
    title("RMS radius versus filter tau");

    nexttile;
    passCounts = groupsummary(T, "Stable");
    bar(categorical(string(passCounts.Stable)), passCounts.GroupCount);
    grid on;
    xlabel("Stable flag"); ylabel("Case count");
    title("Pass/fail distribution");

    pngPath = fullfile(resultsDir, "AMB_Radial_2DOF_SensorDigital_StressSweep_Summary.png");
    svgPath = fullfile(resultsDir, "AMB_Radial_2DOF_SensorDigital_StressSweep_Summary.svg");
    print(gcf, pngPath, "-dpng", "-r180");
    print(gcf, svgPath, "-dsvg");
    fprintf("Summary figure PNG: %s\n", pngPath);
    fprintf("Summary figure SVG: %s\n", svgPath);
end

function sig = getSignal(simOut, name)
    try
        sig = simOut.get(name);
    catch
        sig = evalin("base", name);
    end
end
