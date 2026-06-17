% run_AMB_Radial_2DOF_SensorDigital_ParamSweep_R2024b.m
% Radial 2-DOF AMB sensor/digital-control parameter sweep.
%
% Purpose:
%   Quantify allowable sensor noise, measurement filtering, sampling time,
%   and control delay for the radial 2-DOF AMB model.
%
% Base model:
%   AMB_Radial_2DOF_SensorDigital_R2024b.slx
%
% Sweep variables:
%   position sensor noise std: 0.5 / 2 / 10 um
%   sensor low-pass time constant: 0.1 / 0.5 / 2 ms
%   digital control sample time: 0.05 / 0.2 / 1 ms
%   computation/communication delay: 0 / 0.2 / 1 ms
%
% Output:
%   results/sensor_digital_sweep/AMB_Radial_2DOF_SensorDigital_ParamSweep_Results.csv
%   results/sensor_digital_sweep/AMB_Radial_2DOF_SensorDigital_ParamSweep_Summary.txt
%   results/sensor_digital_sweep/AMB_Radial_2DOF_SensorDigital_ParamSweep_Summary.png/svg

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
steady_rms_limit_mm = 0.01;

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

%% Sweep definition
noiseStdList = [0.5e-6 2e-6 10e-6];
sensorTauList = [0.1e-3 0.5e-3 2e-3];
sampleTimeList = [0.05e-3 0.2e-3 1e-3];
delayList = [0 0.2e-3 1e-3];

velocityNoiseScale = 10; % velocity_noise_std = position_noise_std * velocityNoiseScale, m/s

resultsDir = fullfile(pwd, "results", "sensor_digital_sweep");
if ~exist(resultsDir, "dir")
    mkdir(resultsDir);
end

totalCases = numel(noiseStdList)*numel(sensorTauList)*numel(sampleTimeList)*numel(delayList);
results(totalCases,1) = emptyResult();
caseId = 0;

fprintf("Running %d sensor/digital-control sweep cases ...\n", totalCases);

for sensor_noise_std = noiseStdList
    velocity_noise_std = sensor_noise_std * velocityNoiseScale;
    for sensor_tau = sensorTauList
        for Ts_control = sampleTimeList
            for control_delay = delayList
                caseId = caseId + 1;

                noise_seed_x = 1101 + caseId;
                noise_seed_y = 1201 + caseId;
                noise_seed_xdot = 2101 + caseId;
                noise_seed_ydot = 2201 + caseId;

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
                    metrics = calculateMetrics(signals, warning_radius, steady_rms_limit_mm, ir_max, Udc, t_stop);
                    meas = calculateMeasurementMetrics(signals);
                    failureReason = "";
                    fprintf("stable=%d, maxR=%.6g mm, rms=%.6g mm, peakV=%.6g V\n", ...
                        metrics.stable, metrics.maxRadiusMm, metrics.steadyRmsRadiusMm, metrics.peakVoltageV);
                catch ME
                    metrics = failedMetrics();
                    meas = failedMeasurementMetrics();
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
                    "X_MeasurementRmsError_um", meas.xErrorRmsUm, ...
                    "Y_MeasurementRmsError_um", meas.yErrorRmsUm, ...
                    "Xdot_MeasurementRmsError_mms", meas.xdotErrorRmsMms, ...
                    "Ydot_MeasurementRmsError_mms", meas.ydotErrorRmsMms, ...
                    "Stable", metrics.stable, ...
                    "FailureReason", failureReason);
            end
        end
    end
end

%% Save results
sweepResults = struct2table(results);
csvPath = fullfile(resultsDir, "AMB_Radial_2DOF_SensorDigital_ParamSweep_Results.csv");
writetable(sweepResults, csvPath);

summaryPath = fullfile(resultsDir, "AMB_Radial_2DOF_SensorDigital_ParamSweep_Summary.txt");
writeSummary(summaryPath, sweepResults, warning_radius*1e3, steady_rms_limit_mm);

plotSummary(sweepResults, resultsDir);

fprintf("\nSensor/digital sweep completed.\n");
fprintf("Stable cases: %d / %d\n", nnz(sweepResults.Stable), height(sweepResults));
fprintf("CSV results: %s\n", csvPath);
fprintf("Summary: %s\n", summaryPath);

assignin("base", "sensorDigitalSweepResults", sweepResults);

function signals = readSignals(simOut)
    x = getSignal(simOut, "x_radial"); y = getSignal(simOut, "y_radial");
    xd = getSignal(simOut, "xdot_radial"); yd = getSignal(simOut, "ydot_radial");
    ixr = getSignal(simOut, "ix_ref"); iyr = getSignal(simOut, "iy_ref");
    ixa = getSignal(simOut, "ix_actual"); iya = getSignal(simOut, "iy_actual");
    ux = getSignal(simOut, "ux_amp"); uy = getSignal(simOut, "uy_amp");
    r = getSignal(simOut, "radius_radial");
    xm = getSignal(simOut, "x_measured"); ym = getSignal(simOut, "y_measured");
    xdm = getSignal(simOut, "xdot_measured"); ydm = getSignal(simOut, "ydot_measured");

    signals.t = x.Time(:);
    signals.x = squeeze(x.Data); signals.y = squeeze(y.Data);
    signals.xdot = squeeze(xd.Data); signals.ydot = squeeze(yd.Data);
    signals.ixRef = squeeze(ixr.Data); signals.iyRef = squeeze(iyr.Data);
    signals.ixActual = squeeze(ixa.Data); signals.iyActual = squeeze(iya.Data);
    signals.ux = squeeze(ux.Data); signals.uy = squeeze(uy.Data);
    signals.r = squeeze(r.Data);
    signals.xMeasured = squeeze(xm.Data); signals.yMeasured = squeeze(ym.Data);
    signals.xdotMeasured = squeeze(xdm.Data); signals.ydotMeasured = squeeze(ydm.Data);
    signals.steady = signals.t >= signals.t(end)-0.2;
end

function metrics = calculateMetrics(s, warningRadius, steadyRmsLimitMm, irMax, Udc, tStop)
    %#ok<INUSD>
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

function measurementMetrics = calculateMeasurementMetrics(s)
    measurementMetrics.xErrorRmsUm = sqrt(mean((s.xMeasured-s.x).^2))*1e6;
    measurementMetrics.yErrorRmsUm = sqrt(mean((s.yMeasured-s.y).^2))*1e6;
    measurementMetrics.xdotErrorRmsMms = sqrt(mean((s.xdotMeasured-s.xdot).^2))*1e3;
    measurementMetrics.ydotErrorRmsMms = sqrt(mean((s.ydotMeasured-s.ydot).^2))*1e3;
end

function r = emptyResult()
    r = struct("Case_ID",NaN,"PositionNoise_um",NaN,"VelocityNoise_mms",NaN, ...
        "SensorTau_ms",NaN,"SampleTime_ms",NaN,"ControlDelay_ms",NaN, ...
        "MaxRadius_mm",NaN,"SteadyRmsRadius_mm",NaN,"PeakCurrent_A",NaN, ...
        "MaxTrackingError_A",NaN,"PeakVoltage_V",NaN,"VoltageSatRatio",NaN, ...
        "CurrentRefSatRatio",NaN,"X_MeasurementRmsError_um",NaN, ...
        "Y_MeasurementRmsError_um",NaN,"Xdot_MeasurementRmsError_mms",NaN, ...
        "Ydot_MeasurementRmsError_mms",NaN,"Stable",false,"FailureReason","");
end

function m = failedMetrics()
    m = struct("maxRadiusMm",NaN,"steadyRmsRadiusMm",NaN,"peakCurrentActualA",NaN, ...
        "maxTrackingErrorA",NaN,"peakVoltageV",NaN,"voltageSatRatio",NaN, ...
        "currentRefSatRatio",NaN,"stable",false);
end

function m = failedMeasurementMetrics()
    m = struct("xErrorRmsUm",NaN,"yErrorRmsUm",NaN, ...
        "xdotErrorRmsMms",NaN,"ydotErrorRmsMms",NaN);
end

function writeSummary(path, T, warningRadiusMm, steadyRmsLimitMm)
    fid = fopen(path, "w");
    cleanup = onCleanup(@() fclose(fid));

    fprintf(fid, "Radial 2-DOF AMB Sensor/Digital-Control Parameter Sweep Summary\n");
    fprintf(fid, "Date: 2026-06-10\n\n");
    fprintf(fid, "Acceptance: max radius < %.3f mm, steady RMS radius < %.3f mm, voltage/current saturation ratio < 5%%.\n\n", ...
        warningRadiusMm, steadyRmsLimitMm);
    fprintf(fid, "Total cases: %d\n", height(T));
    fprintf(fid, "Stable cases: %d\n", nnz(T.Stable));
    fprintf(fid, "Failed cases: %d\n\n", nnz(~T.Stable));

    stableRows = T(T.Stable, :);
    if ~isempty(stableRows)
        fprintf(fid, "Stable parameter envelope from tested grid:\n");
        fprintf(fid, "  max position noise std: %.6g um\n", max(stableRows.PositionNoise_um));
        fprintf(fid, "  max sensor low-pass tau: %.6g ms\n", max(stableRows.SensorTau_ms));
        fprintf(fid, "  max sample time: %.6g ms\n", max(stableRows.SampleTime_ms));
        fprintf(fid, "  max control delay: %.6g ms\n\n", max(stableRows.ControlDelay_ms));
    end

    [~, worstRadiusIdx] = max(T.MaxRadius_mm);
    fprintf(fid, "Worst maximum radius case:\n");
    writeRow(fid, T(worstRadiusIdx, :));

    [~, worstVoltageIdx] = max(T.PeakVoltage_V);
    fprintf(fid, "\nWorst peak voltage case:\n");
    writeRow(fid, T(worstVoltageIdx, :));

    [~, worstRmsIdx] = max(T.SteadyRmsRadius_mm);
    fprintf(fid, "\nWorst steady RMS radius case:\n");
    writeRow(fid, T(worstRmsIdx, :));

    if any(~T.Stable)
        fprintf(fid, "\nFailed cases:\n");
        failedRows = T(~T.Stable, :);
        for i = 1:height(failedRows)
            writeRow(fid, failedRows(i, :));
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
    figure("Name", "Radial 2DOF sensor/digital-control parameter sweep", "Color", "w");
    tiledlayout(2, 2, "TileSpacing", "compact", "Padding", "compact");

    nexttile;
    scatter(T.ControlDelay_ms, T.MaxRadius_mm, 46, T.PositionNoise_um, "filled");
    grid on; colorbar;
    xlabel("Control delay / ms"); ylabel("Max radius / mm");
    title("Radius versus delay and noise");

    nexttile;
    scatter(T.SampleTime_ms, T.PeakVoltage_V, 46, T.SensorTau_ms, "filled");
    grid on; colorbar;
    xlabel("Sample time / ms"); ylabel("Peak voltage / V");
    title("Voltage versus sample time and filter tau");

    nexttile;
    scatter(T.PositionNoise_um, T.SteadyRmsRadius_mm, 46, T.ControlDelay_ms, "filled");
    grid on; colorbar;
    xlabel("Position noise std / um"); ylabel("Steady RMS radius / mm");
    title("Steady radius versus noise");

    nexttile;
    passCounts = groupsummary(T, "Stable");
    bar(categorical(string(passCounts.Stable)), passCounts.GroupCount);
    grid on;
    xlabel("Stable flag"); ylabel("Case count");
    title("Pass/fail distribution");

    pngPath = fullfile(resultsDir, "AMB_Radial_2DOF_SensorDigital_ParamSweep_Summary.png");
    svgPath = fullfile(resultsDir, "AMB_Radial_2DOF_SensorDigital_ParamSweep_Summary.svg");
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
