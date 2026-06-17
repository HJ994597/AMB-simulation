% analyze_AMB_Radial_2DOF_DigitalControl_Constraints_R2024b.m
% Convert the radial 2-DOF AMB sensor/digital sweep results into
% preliminary digital-controller design constraints.
%
% This script does not modify or overwrite any Simulink model.

% Constraint status:
%   Level A - recommended design target for the next model stage.
%   Level B - conditional qualification range; requires case-specific
%             nonlinear simulation and later HIL validation.
%   Level C - outside the current validated range; controller/plant
%             redesign is required before use.

% Engineering basis:
%   1) Existing 81-case moderate sweep and 81-case stress sweep.
%   2) Existing nonlinear acceptance criteria.
%   3) Sampling-frequency ratio and delay/filter phase-lag estimates at
%      the 13000 rpm synchronous disturbance frequency.

clear; clc;

rootDir = fileparts(mfilename("fullpath"));
moderateCsv = fullfile(rootDir, "results", "sensor_digital_sweep", ...
    "AMB_Radial_2DOF_SensorDigital_ParamSweep_Results.csv");
stressCsv = fullfile(rootDir, "results", "sensor_digital_stress_sweep", ...
    "AMB_Radial_2DOF_SensorDigital_StressSweep_Results.csv");

assert(isfile(moderateCsv), "Moderate sweep CSV not found: %s", moderateCsv);
assert(isfile(stressCsv), "Stress sweep CSV not found: %s", stressCsv);

moderate = readtable(moderateCsv, TextType="string");
stress = readtable(stressCsv, TextType="string");
moderate.Source = repmat("moderate", height(moderate), 1);
stress.Source = repmat("stress", height(stress), 1);

commonNames = intersect(moderate.Properties.VariableNames, ...
    stress.Properties.VariableNames, "stable");
allResults = [moderate(:, commonNames); stress(:, commonNames)];
allResults.Stable = logical(allResults.Stable);

%% Confirmed model operating point and acceptance criteria
speed_rpm = 13000;
rotationFrequency_Hz = speed_rpm / 60;
warningRadius_mm = 0.300;
steadyRmsLimit_mm = 0.010;
saturationRatioLimit = 0.05;

%% Preliminary design constraints derived from the completed sweeps
parameter = ["Position sensor noise std"; "Sensor LPF time constant"; ...
    "Controller sample time"; "Total control delay"];
unit = ["um"; "ms"; "ms"; "ms"];
levelA = ["<= 2"; "0.3 to 1.0"; "<= 0.2"; "<= 0.2"];
levelB = ["> 2 to 10"; "> 1 to 2"; "> 0.2 to 1"; "> 0.2 to 2"];
levelC = ["> 10"; "> 2"; "> 1"; "> 2"];
basis = [ ...
    "Moderate grid passed through 10 um, but stress failures increase above 10 um"; ...
    "0.5 to 1 ms gives useful filtering without the 5 ms stress-grid lag"; ...
    "0.2 ms gives 5 kHz sampling and 23.1 samples per synchronous cycle"; ...
    "0.2 ms contributes about 15.6 deg synchronous delay phase"];

constraints = table(parameter, unit, levelA, levelB, levelC, basis, ...
    'VariableNames', ["Parameter","Unit","Level_A_Recommended", ...
    "Level_B_Conditional","Level_C_Redesign","Engineering_Basis"]);

%% Empirical stability statistics
moderateStableRate = mean(moderate.Stable);
stressStableRate = mean(stress.Stable);

allResults.ConstraintRegion = classifyRegion(allResults);
regionNames = ["A_recommended"; "B_conditional"; "C_redesign"];
caseCount = zeros(3,1);
stableCount = zeros(3,1);
stableRate = NaN(3,1);
for k = 1:numel(regionNames)
    inRegion = allResults.ConstraintRegion == regionNames(k);
    caseCount(k) = nnz(inRegion);
    stableCount(k) = nnz(allResults.Stable(inRegion));
    if caseCount(k) > 0
        stableRate(k) = stableCount(k) / caseCount(k);
    end
end
regionStatistics = table(regionNames, caseCount, stableCount, stableRate, ...
    'VariableNames', ["ConstraintRegion","CaseCount","StableCount","StableRate"]);

%% Timing and phase-lag engineering checks
timingCases = table([0.1;0.2;1;2;5], 'VariableNames', "SampleTime_ms");
timingCases.SamplingFrequency_Hz = 1000 ./ timingCases.SampleTime_ms;
timingCases.SamplesPerSynchronousCycle = ...
    timingCases.SamplingFrequency_Hz / rotationFrequency_Hz;

delayCases = table([0.2;1;2;5], 'VariableNames', "Delay_ms");
delayCases.DelayPhaseAtSync_deg = ...
    360 * rotationFrequency_Hz .* delayCases.Delay_ms / 1000;

filterCases = table([0.1;0.5;1;2;5], 'VariableNames', "SensorTau_ms");
filterCases.FilterPhaseAtSync_deg = atan(2*pi*rotationFrequency_Hz .* ...
    filterCases.SensorTau_ms / 1000) * 180/pi;
filterCases.AttenuationAtSync = 1 ./ sqrt(1 + (2*pi*rotationFrequency_Hz .* ...
    filterCases.SensorTau_ms / 1000).^2);

%% Output files
resultsDir = fullfile(rootDir, "results", "digital_control_constraints");
if ~exist(resultsDir, "dir")
    mkdir(resultsDir);
end

writetable(constraints, fullfile(resultsDir, ...
    "AMB_Radial_2DOF_DigitalControl_Constraints.csv"));
writetable(regionStatistics, fullfile(resultsDir, ...
    "AMB_Radial_2DOF_DigitalControl_RegionStatistics.csv"));
writetable(timingCases, fullfile(resultsDir, ...
    "AMB_Radial_2DOF_DigitalControl_SamplingChecks.csv"));
writetable(delayCases, fullfile(resultsDir, ...
    "AMB_Radial_2DOF_DigitalControl_DelayChecks.csv"));
writetable(filterCases, fullfile(resultsDir, ...
    "AMB_Radial_2DOF_DigitalControl_FilterChecks.csv"));

summaryPath = fullfile(resultsDir, ...
    "AMB_Radial_2DOF_DigitalControl_Constraints_Summary.txt");
writeSummary(summaryPath, constraints, regionStatistics, ...
    moderateStableRate, stressStableRate, rotationFrequency_Hz, ...
    warningRadius_mm, steadyRmsLimit_mm, saturationRatioLimit);

plotConstraints(allResults, resultsDir, rotationFrequency_Hz);

fprintf("Digital-control constraint analysis completed.\n");
fprintf("Moderate sweep stable rate: %.1f %%\n", 100*moderateStableRate);
fprintf("Stress sweep stable rate: %.1f %%\n", 100*stressStableRate);
fprintf("Recommended target: noise <= 2 um, tau = 0.3-1 ms, Ts <= 0.2 ms, delay <= 0.2 ms.\n");
fprintf("Output folder: %s\n", resultsDir);

assignin("base", "digitalControlConstraints", constraints);
assignin("base", "digitalControlRegionStatistics", regionStatistics);

function region = classifyRegion(T)
    n = height(T);
    region = repmat("C_redesign", n, 1);

    inA = T.PositionNoise_um <= 2 & ...
        T.SensorTau_ms >= 0.3 & T.SensorTau_ms <= 1 & ...
        T.SampleTime_ms <= 0.2 & T.ControlDelay_ms <= 0.2;

    inB = T.PositionNoise_um <= 10 & ...
        T.SensorTau_ms <= 2 & ...
        T.SampleTime_ms <= 1 & T.ControlDelay_ms <= 2;

    region(inB) = "B_conditional";
    region(inA) = "A_recommended";
end

function writeSummary(path, C, R, moderateRate, stressRate, fSync, ...
        warningRadiusMm, steadyRmsLimitMm, satRatioLimit)
    fid = fopen(path, "w");
    assert(fid >= 0, "Unable to create summary: %s", path);
    cleanup = onCleanup(@() fclose(fid));

    fprintf(fid, "Radial 2-DOF AMB Digital-Control Design Constraints\n");
    fprintf(fid, "Date: 2026-06-10\n\n");
    fprintf(fid, "DESIGN STAGE\n");
    fprintf(fid, "Convert nonlinear sensor/digital sweep results into preliminary controller implementation constraints.\n\n");
    fprintf(fid, "CONFIRMED OPERATING POINT\n");
    fprintf(fid, "Speed: 13000 rpm; synchronous frequency: %.6g Hz.\n", fSync);
    fprintf(fid, "Acceptance: max radius < %.3f mm; steady RMS radius < %.3f mm; voltage/current-reference saturation < %.1f %%.\n\n", ...
        warningRadiusMm, steadyRmsLimitMm, 100*satRatioLimit);
    fprintf(fid, "CALCULATION RESULTS\n");
    fprintf(fid, "Moderate sweep stable rate: %.1f %% (81 cases).\n", 100*moderateRate);
    fprintf(fid, "Stress sweep stable rate: %.1f %% (81 cases).\n\n", 100*stressRate);

    for k = 1:height(C)
        fprintf(fid, "%s [%s]\n", C.Parameter(k), C.Unit(k));
        fprintf(fid, "  Level A recommended: %s\n", C.Level_A_Recommended(k));
        fprintf(fid, "  Level B conditional: %s\n", C.Level_B_Conditional(k));
        fprintf(fid, "  Level C redesign: %s\n", C.Level_C_Redesign(k));
        fprintf(fid, "  Basis: %s\n", C.Engineering_Basis(k));
    end

    fprintf(fid, "\nEMPIRICAL REGION STATISTICS\n");
    for k = 1:height(R)
        fprintf(fid, "%s: %d cases, %d stable, stable rate %.1f %%.\n", ...
            R.ConstraintRegion(k), R.CaseCount(k), R.StableCount(k), 100*R.StableRate(k));
    end

    fprintf(fid, "\nENGINEERING INTERPRETATION\n");
    fprintf(fid, "Level A is the target specification for the next variable-speed model and controller implementation.\n");
    fprintf(fid, "Level B is not a general guarantee. Each combined parameter set must pass nonlinear simulation and HIL tests.\n");
    fprintf(fid, "Level C indicates that the present PID/current-loop structure has insufficient demonstrated margin.\n");
    fprintf(fid, "Large sampling time, computation delay, and filter lag must not be allocated independently because their phase lags accumulate.\n\n");

    fprintf(fid, "ITEMS REQUIRING VALIDATION\n");
    fprintf(fid, "1. Replace assumed sensor noise with measured PSD and bias/drift data.\n");
    fprintf(fid, "2. Measure ADC, computation, PWM update, and communication delay separately.\n");
    fprintf(fid, "3. Verify phase/gain margin using a linearized discrete plant and discrete controller.\n");
    fprintf(fid, "4. Verify the constraints under speed ramp, parameter uncertainty, and power-amplifier nonlinearity.\n");
    fprintf(fid, "5. Confirm the final constraints by controller-in-the-loop or hardware-in-the-loop testing.\n");
end

function plotConstraints(T, resultsDir, fSync)
    fig = figure("Color","w", "Position", [100 100 1250 760]);
    tl = tiledlayout(fig, 2, 2, "Padding","compact", "TileSpacing","compact");
    title(tl, "Radial 2-DOF AMB digital-control constraint basis");

    nexttile;
    stable = T.Stable;
    scatter(T.SampleTime_ms(stable), T.ControlDelay_ms(stable), 45, ...
        T.PositionNoise_um(stable), "filled"); hold on;
    scatter(T.SampleTime_ms(~stable), T.ControlDelay_ms(~stable), 55, ...
        T.PositionNoise_um(~stable), "x", "LineWidth", 1.2);
    xline(0.2, "--", "Level A Ts"); yline(0.2, "--", "Level A delay");
    xline(1, ":", "Level B Ts"); yline(2, ":", "Level B delay");
    grid on; xlabel("Sample time / ms"); ylabel("Control delay / ms");
    title("Stable and failed combinations"); colorbar.Label.String = "Noise std / um";
    legend("Stable","Failed", Location="northwest");

    nexttile;
    scatter(T.SensorTau_ms(stable), T.SteadyRmsRadius_mm(stable), 45, ...
        T.PositionNoise_um(stable), "filled"); hold on;
    scatter(T.SensorTau_ms(~stable), T.SteadyRmsRadius_mm(~stable), 55, ...
        T.PositionNoise_um(~stable), "x", "LineWidth", 1.2);
    yline(0.010, "r--", "RMS limit"); xline(1, "--", "Level A upper tau");
    grid on; xlabel("Sensor LPF tau / ms"); ylabel("Steady RMS radius / mm");
    title("Filter lag and steady vibration"); colorbar.Label.String = "Noise std / um";

    nexttile;
    Ts = [0.1 0.2 1 2 5];
    samplesPerCycle = (1000./Ts) / fSync;
    bar(Ts, samplesPerCycle); hold on; yline(20, "r--", "20 samples/cycle");
    grid on; xlabel("Sample time / ms"); ylabel("Samples per synchronous cycle");
    title("Sampling resolution at 13000 rpm");

    nexttile;
    delay = linspace(0,5,101);
    delayPhase = 360*fSync.*delay/1000;
    tau = delay;
    filterPhase = atan(2*pi*fSync.*tau/1000)*180/pi;
    plot(delay, delayPhase, "LineWidth", 1.5); hold on;
    plot(tau, filterPhase, "LineWidth", 1.5);
    xline(0.2, "--", "Level A"); grid on;
    xlabel("Delay or filter tau / ms"); ylabel("Phase lag at synchronous frequency / deg");
    title("Timing-related phase lag estimate");
    legend("Pure delay","First-order filter", Location="northwest");

    pngPath = fullfile(resultsDir, "AMB_Radial_2DOF_DigitalControl_Constraints.png");
    svgPath = fullfile(resultsDir, "AMB_Radial_2DOF_DigitalControl_Constraints.svg");
    exportgraphics(fig, pngPath, Resolution=180);
    print(fig, svgPath, "-dsvg");
    close(fig);
end
