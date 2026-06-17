% run_AMB_Radial_2DOF_PID_TuningSweep_R2024b.m
% Radial 2-DOF AMB outer-loop PID tuning sweep.
%
% Scope:
%   - Uses the existing radial 2-DOF model with fixed-speed unbalance,
%     R-L coil dynamics, inner current PI loop, and amplifier voltage limit.
%   - Sweeps outer-loop Kp_r / Ki_r / Kd_r.
%   - Evaluates two scenarios for every PID set:
%       1) return-to-center transient, with unbalance force disabled;
%       2) fixed-speed unbalance operation at 13000 rpm and 882 g*mm.
%
% Output:
%   results/PID_tuning_sweep/AMB_Radial_2DOF_PID_TuningSweep_Results.csv
%   results/PID_tuning_sweep/AMB_Radial_2DOF_PID_TuningSweep_Summary.txt
%   results/PID_tuning_sweep/AMB_Radial_2DOF_PID_TuningSweep_Summary.png/svg

clear; clc;

model = "AMB_Radial_2DOF_FixedSpeedUnbalance_RLCoil_VLimit_R2024b";
modelFile = model + ".slx";

if ~isfile(modelFile)
    error("Model file not found: %s. Run build_AMB_Radial_2DOF_FixedSpeedUnbalance_RLCoil_VLimit_R2024b.m first.", modelFile);
end
if ~bdIsLoaded(model)
    load_system(model);
end

%% Baseline design parameters
m = 1200;
gr0 = 0.8e-3;
ir0 = 10;
ir_max = 9;
Fr_peak = 6e3;
Kr = Fr_peak * gr0^2 / (ir0 + ir_max)^2;
gap_reg = 0.15 * gr0;

x_ref = 0; y_ref = 0;
xdot_init = 0; ydot_init = 0;
warning_radius = 0.30e-3;
backup_clearance = 0.45e-3;
acceptance_radius = 0.95 * backup_clearance;
final_radius_limit = 0.02e-3;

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

%% Outer-loop PID sweep definition
KpList = [1.5e4 2.5e4 3.5e4];
KiList = [5.0e4 1.0e5 2.0e5];
KdList = [150 250 400];

resultsDir = fullfile(pwd, "results", "PID_tuning_sweep");
if ~exist(resultsDir, "dir")
    mkdir(resultsDir);
end

totalCases = numel(KpList) * numel(KiList) * numel(KdList);
results(totalCases,1) = emptyResult();
caseId = 0;

fprintf("Running radial 2-DOF PID tuning sweep: %d PID sets, two scenarios each ...\n", totalCases);

for Kp_r = KpList
    for Ki_r = KiList
        for Kd_r = KdList
            caseId = caseId + 1;
            i_int_max = 1.0;
            e_int_limit = i_int_max / Ki_r;

            fprintf("Case %02d/%02d: Kp=%.4g, Ki=%.4g, Kd=%.4g ... ", ...
                caseId, totalCases, Kp_r, Ki_r, Kd_r);

            try
                returnOut = runScenario(model, "return", Kp_r, Ki_r, Kd_r, e_int_limit, ...
                    m, gr0, ir0, ir_max, Kr, gap_reg, x_ref, y_ref, ...
                    0.05e-3, 0.05e-3, xdot_init, ydot_init, ...
                    speed_rpm, omega, rotation_frequency, unbalance_gmm, ...
                    unbalance_kgm, 0, phase0, R_coil, L_coil, Udc, ...
                    i_actual0, Kp_cur, Ki_cur, u_int_max, ierr_int_limit, t_stop);
                returnMetrics = calculateMetrics(returnOut, warning_radius, final_radius_limit, ir_max, Udc, NaN, t_stop);

                unbalanceOut = runScenario(model, "unbalance", Kp_r, Ki_r, Kd_r, e_int_limit, ...
                    m, gr0, ir0, ir_max, Kr, gap_reg, x_ref, y_ref, ...
                    0, 0, xdot_init, ydot_init, ...
                    speed_rpm, omega, rotation_frequency, unbalance_gmm, ...
                    unbalance_kgm, unbalance_force_amplitude, phase0, R_coil, L_coil, Udc, ...
                    i_actual0, Kp_cur, Ki_cur, u_int_max, ierr_int_limit, t_stop);
                unbalanceMetrics = calculateMetrics(unbalanceOut, warning_radius, final_radius_limit, ir_max, Udc, rotation_frequency, t_stop);

                stable = returnMetrics.stableReturn && unbalanceMetrics.stableUnbalance;
                failureReason = "";
                fprintf("stable=%d, return maxR=%.6g mm, unb maxR=%.6g mm\n", ...
                    stable, returnMetrics.maxRadiusMm, unbalanceMetrics.maxRadiusMm);
            catch ME
                returnMetrics = failedMetrics();
                unbalanceMetrics = failedMetrics();
                stable = false;
                failureReason = "sim_error: " + string(ME.message);
                fprintf("failed\n");
            end

            score = calculateScore(returnMetrics, unbalanceMetrics, Udc, ir_max);

            results(caseId) = struct( ...
                "Case_ID", caseId, ...
                "Kp_r", Kp_r, ...
                "Ki_r", Ki_r, ...
                "Kd_r", Kd_r, ...
                "Return_MaxRadius_mm", returnMetrics.maxRadiusMm, ...
                "Return_FinalRadius_mm", returnMetrics.finalRadiusMm, ...
                "Return_SettlingTime_s", returnMetrics.settlingTimeS, ...
                "Return_PeakCurrent_A", returnMetrics.peakCurrentActualA, ...
                "Return_PeakVoltage_V", returnMetrics.peakVoltageV, ...
                "Return_CurrentSatRatio", returnMetrics.currentRefSatRatio, ...
                "Return_VoltageSatRatio", returnMetrics.voltageSatRatio, ...
                "Unbalance_MaxRadius_mm", unbalanceMetrics.maxRadiusMm, ...
                "Unbalance_SteadyRmsRadius_mm", unbalanceMetrics.steadyRmsRadiusMm, ...
                "Unbalance_PeakCurrent_A", unbalanceMetrics.peakCurrentActualA, ...
                "Unbalance_MaxTrackingError_A", unbalanceMetrics.maxTrackingErrorA, ...
                "Unbalance_PeakVoltage_V", unbalanceMetrics.peakVoltageV, ...
                "Unbalance_CurrentSatRatio", unbalanceMetrics.currentRefSatRatio, ...
                "Unbalance_VoltageSatRatio", unbalanceMetrics.voltageSatRatio, ...
                "Unbalance_DominantFrequency_Hz", unbalanceMetrics.dominantFrequencyHz, ...
                "Unbalance_FrequencyErrorRatio", unbalanceMetrics.frequencyErrorRatio, ...
                "Stable", stable, ...
                "Score", score, ...
                "FailureReason", failureReason);
        end
    end
end

%% Save results and plots
sweepResults = struct2table(results);
csvPath = fullfile(resultsDir, "AMB_Radial_2DOF_PID_TuningSweep_Results.csv");
writetable(sweepResults, csvPath);

summaryPath = fullfile(resultsDir, "AMB_Radial_2DOF_PID_TuningSweep_Summary.txt");
writeSummary(summaryPath, sweepResults);

plotSummary(sweepResults, resultsDir);

fprintf("\nPID tuning sweep completed.\n");
fprintf("Stable PID sets: %d / %d\n", nnz(sweepResults.Stable), height(sweepResults));
fprintf("CSV results: %s\n", csvPath);
fprintf("Summary: %s\n", summaryPath);

assignin("base", "radialPidTuningSweepResults", sweepResults);

function simOut = runScenario(model, scenarioName, Kp_r, Ki_r, Kd_r, e_int_limit, ...
        m, gr0, ir0, ir_max, Kr, gap_reg, x_ref, y_ref, ...
        x_init, y_init, xdot_init, ydot_init, ...
        speed_rpm, omega, rotation_frequency, unbalance_gmm, ...
        unbalance_kgm, unbalance_force_amplitude, phase0, R_coil, L_coil, Udc, ...
        i_actual0, Kp_cur, Ki_cur, u_int_max, ierr_int_limit, t_stop)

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
        "ierr_int_limit", ierr_int_limit
        };

    for k = 1:size(variables,1)
        simIn = simIn.setVariable(variables{k,1}, variables{k,2});
    end
    simIn = simIn.setVariable("scenarioName", scenarioName);
    simOut = sim(simIn);
end

function metrics = calculateMetrics(simOut, warningRadius, finalRadiusLimit, irMax, Udc, rotationFrequency, tStop)
    x = getSignal(simOut, "x_radial"); y = getSignal(simOut, "y_radial");
    r = getSignal(simOut, "radius_radial");
    ixr = getSignal(simOut, "ix_ref"); iyr = getSignal(simOut, "iy_ref");
    ixa = getSignal(simOut, "ix_actual"); iya = getSignal(simOut, "iy_actual");
    ux = getSignal(simOut, "ux_amp"); uy = getSignal(simOut, "uy_amp");

    t = x.Time(:);
    xd = squeeze(x.Data); yd = squeeze(y.Data); rd = squeeze(r.Data);
    ixrd = squeeze(ixr.Data); iyrd = squeeze(iyr.Data);
    ixad = squeeze(ixa.Data); iyad = squeeze(iya.Data);
    uxd = squeeze(ux.Data); uyd = squeeze(uy.Data);
    steady = t >= tStop - 0.2;

    metrics.maxRadiusMm = max(rd) * 1e3;
    metrics.finalRadiusMm = rd(end) * 1e3;
    metrics.steadyRmsRadiusMm = sqrt(mean(rd(steady).^2)) * 1e3;
    metrics.peakCurrentRefA = max([abs(ixrd); abs(iyrd)]);
    metrics.peakCurrentActualA = max([abs(ixad); abs(iyad)]);
    metrics.maxTrackingErrorA = max([abs(ixrd-ixad); abs(iyrd-iyad)]);
    metrics.peakVoltageV = max([abs(uxd); abs(uyd)]);
    metrics.voltageSatRatio = mean((abs(uxd)>=0.999*Udc) | (abs(uyd)>=0.999*Udc));
    metrics.currentRefSatRatio = mean((abs(ixrd)>=0.999*irMax) | (abs(iyrd)>=0.999*irMax));

    settleLimit = 0.02e-3;
    above = rd > settleLimit;
    if any(above)
        lastAbove = find(above, 1, "last");
        if lastAbove < numel(t)
            metrics.settlingTimeS = t(lastAbove + 1);
        else
            metrics.settlingTimeS = NaN;
        end
    else
        metrics.settlingTimeS = 0;
    end

    metrics.frequencyErrorRatio = NaN;
    metrics.dominantFrequencyHz = NaN;
    frequencyPass = true;
    if ~isnan(rotationFrequency)
        ts = t(steady);
        xs = xd(steady) - mean(xd(steady));
        fs = 1 / median(diff(ts));
        n = numel(xs);
        f = (0:n-1)' * fs / n;
        a = abs(fft(xs));
        mask = f > 0 & f <= fs/2;
        fp = f(mask); ap = a(mask);
        [~, idx] = max(ap);
        metrics.dominantFrequencyHz = fp(idx);
        metrics.frequencyErrorRatio = abs(metrics.dominantFrequencyHz - rotationFrequency) / rotationFrequency;
        frequencyPass = metrics.frequencyErrorRatio < 0.02;
    end

    metrics.stableReturn = metrics.maxRadiusMm < warningRadius*1e3 && ...
        metrics.finalRadiusMm < finalRadiusLimit*1e3 && ...
        metrics.currentRefSatRatio < 0.05 && metrics.voltageSatRatio < 0.05 && ...
        ~isnan(metrics.settlingTimeS);
    metrics.stableUnbalance = metrics.maxRadiusMm < warningRadius*1e3 && ...
        metrics.currentRefSatRatio < 0.05 && metrics.voltageSatRatio < 0.05 && frequencyPass;
end

function score = calculateScore(returnMetrics, unbalanceMetrics, Udc, irMax)
    if isnan(returnMetrics.maxRadiusMm) || isnan(unbalanceMetrics.maxRadiusMm)
        score = Inf;
        return;
    end
    settlingPenalty = returnMetrics.settlingTimeS;
    if isnan(settlingPenalty)
        settlingPenalty = 10;
    end
    score = ...
        2.0 * unbalanceMetrics.steadyRmsRadiusMm / 0.002 + ...
        1.2 * unbalanceMetrics.maxRadiusMm / 0.03 + ...
        1.0 * returnMetrics.settlingTimeS / 0.10 + ...
        0.8 * returnMetrics.peakCurrentActualA / irMax + ...
        0.8 * unbalanceMetrics.peakCurrentActualA / irMax + ...
        0.5 * max(returnMetrics.peakVoltageV, unbalanceMetrics.peakVoltageV) / Udc + ...
        4.0 * settlingPenalty * double(isnan(returnMetrics.settlingTimeS));
end

function r = emptyResult()
    r = struct("Case_ID",NaN,"Kp_r",NaN,"Ki_r",NaN,"Kd_r",NaN, ...
        "Return_MaxRadius_mm",NaN,"Return_FinalRadius_mm",NaN, ...
        "Return_SettlingTime_s",NaN,"Return_PeakCurrent_A",NaN, ...
        "Return_PeakVoltage_V",NaN,"Return_CurrentSatRatio",NaN, ...
        "Return_VoltageSatRatio",NaN, ...
        "Unbalance_MaxRadius_mm",NaN,"Unbalance_SteadyRmsRadius_mm",NaN, ...
        "Unbalance_PeakCurrent_A",NaN,"Unbalance_MaxTrackingError_A",NaN, ...
        "Unbalance_PeakVoltage_V",NaN,"Unbalance_CurrentSatRatio",NaN, ...
        "Unbalance_VoltageSatRatio",NaN,"Unbalance_DominantFrequency_Hz",NaN, ...
        "Unbalance_FrequencyErrorRatio",NaN,"Stable",false,"Score",Inf, ...
        "FailureReason","");
end

function m = failedMetrics()
    m = struct("maxRadiusMm",NaN,"finalRadiusMm",NaN,"steadyRmsRadiusMm",NaN, ...
        "peakCurrentRefA",NaN,"peakCurrentActualA",NaN,"maxTrackingErrorA",NaN, ...
        "peakVoltageV",NaN,"voltageSatRatio",NaN,"currentRefSatRatio",NaN, ...
        "settlingTimeS",NaN,"frequencyErrorRatio",NaN,"dominantFrequencyHz",NaN, ...
        "stableReturn",false,"stableUnbalance",false);
end

function writeSummary(path, T)
    fid = fopen(path, "w");
    cleanup = onCleanup(@() fclose(fid));

    fprintf(fid, "Radial 2-DOF AMB PID Tuning Sweep Summary\n");
    fprintf(fid, "Date: 2026-06-10\n\n");
    fprintf(fid, "Sweep variables: Kp_r=[1.5e4,2.5e4,3.5e4], Ki_r=[5e4,1e5,2e5], Kd_r=[150,250,400]\n");
    fprintf(fid, "Scenarios per PID set: return-to-center transient and fixed-speed unbalance operation.\n\n");
    fprintf(fid, "Total PID sets: %d\n", height(T));
    fprintf(fid, "Stable PID sets: %d\n", nnz(T.Stable));
    fprintf(fid, "Failed PID sets: %d\n\n", nnz(~T.Stable));

    stableRows = T(T.Stable, :);
    if ~isempty(stableRows)
        [~, bestLocal] = min(stableRows.Score);
        best = stableRows(bestLocal, :);
        fprintf(fid, "Recommended PID set by composite score:\n");
        writeRow(fid, best);
    else
        fprintf(fid, "No stable PID set found under current acceptance criteria.\n");
    end

    [~, minUnbRadiusIdx] = min(T.Unbalance_SteadyRmsRadius_mm);
    fprintf(fid, "\nMinimum unbalance steady RMS radius case:\n");
    writeRow(fid, T(minUnbRadiusIdx, :));

    [~, minReturnSettlingIdx] = min(T.Return_SettlingTime_s);
    fprintf(fid, "\nMinimum return settling time case:\n");
    writeRow(fid, T(minReturnSettlingIdx, :));

    [~, maxCurrentIdx] = max(max(T.Return_PeakCurrent_A, T.Unbalance_PeakCurrent_A));
    fprintf(fid, "\nMaximum peak current case:\n");
    writeRow(fid, T(maxCurrentIdx, :));
end

function writeRow(fid, row)
    names = row.Properties.VariableNames;
    for i = 1:numel(names)
        value = row.(names{i});
        if isstring(value)
            fprintf(fid, "  %s: %s\n", names{i}, value);
        elseif islogical(value)
            fprintf(fid, "  %s: %d\n", names{i}, value);
        elseif isnumeric(value)
            fprintf(fid, "  %s: %.12g\n", names{i}, value);
        else
            fprintf(fid, "  %s: %s\n", names{i}, string(value));
        end
    end
end

function plotSummary(T, resultsDir)
    figure("Name", "Radial 2DOF AMB PID tuning sweep", "Color", "w");
    tiledlayout(2, 2, "TileSpacing", "compact", "Padding", "compact");

    nexttile;
    scatter(T.Kp_r, T.Unbalance_SteadyRmsRadius_mm, 60, T.Kd_r, "filled");
    grid on; colorbar;
    xlabel("Kp_r / A/m"); ylabel("Unbalance steady RMS radius / mm");
    title("Running vibration versus Kp/Kd");

    nexttile;
    scatter(T.Kd_r, T.Return_SettlingTime_s, 60, T.Kp_r, "filled");
    grid on; colorbar;
    xlabel("Kd_r / A/(m/s)"); ylabel("Return settling time / s");
    title("Return transient versus damping");

    nexttile;
    scatter(T.Ki_r, T.Score, 60, double(T.Stable), "filled");
    grid on; colorbar;
    xlabel("Ki_r / A/(m*s)"); ylabel("Composite score");
    title("Composite tuning score");

    nexttile;
    passCounts = groupsummary(T, "Stable");
    bar(categorical(string(passCounts.Stable)), passCounts.GroupCount);
    grid on;
    xlabel("Stable flag"); ylabel("PID set count");
    title("Pass/fail distribution");

    pngPath = fullfile(resultsDir, "AMB_Radial_2DOF_PID_TuningSweep_Summary.png");
    svgPath = fullfile(resultsDir, "AMB_Radial_2DOF_PID_TuningSweep_Summary.svg");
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
