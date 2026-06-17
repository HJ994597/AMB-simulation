% run_AMB_Axial_PID_RLCoil_VLimit_ParamSweep_R2024b.m
% Parameter sweep for the axial 1-DOF AMB model with:
% 1) outer PID position loop,
% 2) inner PI current loop,
% 3) coil R-L dynamics,
% 4) power amplifier voltage limit.
%
% The sweep covers 81 cases:
% m = 800 / 1200 / 1800 kg
% L_coil = 10 / 20 / 40 mH
% Udc = 80 / 120 / 200 V
% z0 = 0.05 / 0.10 / 0.30 mm

clear; clc;

model = "AMB_Axial_1DOF_PID_RLCoil_VLimit_R2024b";
buildScript = "build_AMB_Axial_1DOF_PID_RLCoil_VLimit_R2024b";

%% Build or refresh the model once.
% The build script creates the model, assigns baseline parameters, and runs
% one baseline simulation. After that this sweep only changes workspace
% parameters and calls sim(model).
fprintf("Building model with %s.m ...\n", buildScript);
run(buildScript);

% The build script starts with clear; clc; because it is also usable as a
% standalone model builder. Re-declare sweep-script variables after run().
model = "AMB_Axial_1DOF_PID_RLCoil_VLimit_R2024b";
resultsDir = fullfile(pwd, "results");

if ~exist(resultsDir, "dir")
    mkdir(resultsDir);
end

if ~bdIsLoaded(model)
    load_system(model);
end

%% Sweep definition
massList = [800 1200 1800];             % kg
LList = [10e-3 20e-3 40e-3];            % H
UdcList = [80 120 200];                 % V
z0List = [0.05e-3 0.10e-3 0.30e-3];     % m

% Engineering acceptance thresholds.
zLimitMm = 0.7;
zHitRatio = 0.95;
zTolMm = 0.02;
zdotTol = 1e-4;
satRatioLimit = 0.05;

% Preallocate result storage.
totalCases = numel(massList) * numel(LList) * numel(UdcList) * numel(z0List);
results(totalCases, 1) = struct( ...
    "case_id", NaN, ...
    "m_kg", NaN, ...
    "L_mH", NaN, ...
    "Udc_V", NaN, ...
    "z0_mm", NaN, ...
    "max_abs_z_mm", NaN, ...
    "final_z_mm", NaN, ...
    "settling_time_s", NaN, ...
    "max_abs_zdot_mps", NaN, ...
    "final_zdot_mps", NaN, ...
    "max_abs_ic_ref_A", NaN, ...
    "max_abs_ic_actual_A", NaN, ...
    "max_abs_current_tracking_error_A", NaN, ...
    "max_abs_u_V", NaN, ...
    "voltage_sat_ratio", NaN, ...
    "current_ref_sat_ratio", NaN, ...
    "max_Fm_kN", NaN, ...
    "final_Fm_kN", NaN, ...
    "hit_z_limit", false, ...
    "voltage_saturated_long", false, ...
    "current_saturated_long", false, ...
    "stable", false, ...
    "failure_reason", "" ...
    );

caseId = 0;
worstScore = -Inf;
worstCase = struct();

fprintf("Running %d sweep cases ...\n", totalCases);

for mCase = massList
    for LCase = LList
        for UCase = UdcList
            for z0Case = z0List
                caseId = caseId + 1;

                assignin("base", "m", mCase);
                assignin("base", "L_coil", LCase);
                assignin("base", "Udc", UCase);
                assignin("base", "z0", z0Case);

                % Update dependent feedforward current for the current mass.
                AMB_K = evalin("base", "AMB_K");
                g0 = evalin("base", "g0");
                i0 = evalin("base", "i0");
                g_const = evalin("base", "g_const");
                ic_ff = mCase * g_const * g0^2 / (4 * AMB_K * i0);
                assignin("base", "ic_ff", ic_ff);

                fprintf("Case %02d/%02d: m=%g kg, L=%g mH, Udc=%g V, z0=%g mm ... ", ...
                    caseId, totalCases, mCase, LCase * 1e3, UCase, z0Case * 1e3);

                try
                    simOut = sim(model, "StopTime", "0.5");
                    metrics = calculateMetrics(simOut, zLimitMm, zHitRatio, zTolMm, zdotTol, satRatioLimit);
                    fprintf("%s\n", string(metrics.stable));
                catch ME
                    metrics = failedMetrics("sim_error: " + string(ME.message));
                    fprintf("failed: %s\n", ME.message);
                end

                results(caseId) = struct( ...
                    "case_id", caseId, ...
                    "m_kg", mCase, ...
                    "L_mH", LCase * 1e3, ...
                    "Udc_V", UCase, ...
                    "z0_mm", z0Case * 1e3, ...
                    "max_abs_z_mm", metrics.max_abs_z_mm, ...
                    "final_z_mm", metrics.final_z_mm, ...
                    "settling_time_s", metrics.settling_time_s, ...
                    "max_abs_zdot_mps", metrics.max_abs_zdot_mps, ...
                    "final_zdot_mps", metrics.final_zdot_mps, ...
                    "max_abs_ic_ref_A", metrics.max_abs_ic_ref_A, ...
                    "max_abs_ic_actual_A", metrics.max_abs_ic_actual_A, ...
                    "max_abs_current_tracking_error_A", metrics.max_abs_current_tracking_error_A, ...
                    "max_abs_u_V", metrics.max_abs_u_V, ...
                    "voltage_sat_ratio", metrics.voltage_sat_ratio, ...
                    "current_ref_sat_ratio", metrics.current_ref_sat_ratio, ...
                    "max_Fm_kN", metrics.max_Fm_kN, ...
                    "final_Fm_kN", metrics.final_Fm_kN, ...
                    "hit_z_limit", metrics.hit_z_limit, ...
                    "voltage_saturated_long", metrics.voltage_saturated_long, ...
                    "current_saturated_long", metrics.current_saturated_long, ...
                    "stable", metrics.stable, ...
                    "failure_reason", metrics.failure_reason ...
                    );

                score = metrics.max_abs_z_mm ...
                    + 0.2 * metrics.max_abs_current_tracking_error_A ...
                    + 0.01 * metrics.max_abs_u_V ...
                    + 10 * double(~metrics.stable);

                if score > worstScore
                    worstScore = score;
                    worstCase.case_id = caseId;
                    worstCase.m_kg = mCase;
                    worstCase.L_mH = LCase * 1e3;
                    worstCase.Udc_V = UCase;
                    worstCase.z0_mm = z0Case * 1e3;
                    worstCase.simOut = simOut;
                    worstCase.metrics = metrics;
                end
            end
        end
    end
end

%% Save results
sweepResults = struct2table(results);
csvPath = fullfile(resultsDir, "AMB_Axial_PID_RLCoil_ParamSweep_Results.csv");
writetable(sweepResults, csvPath);

summaryPath = fullfile(resultsDir, "AMB_Axial_PID_RLCoil_ParamSweep_Summary.txt");
writeSummary(summaryPath, sweepResults, worstCase);

plotPath = fullfile(resultsDir, "AMB_Axial_PID_RLCoil_WorstCase_Response.png");
plotWorstCase(worstCase, zLimitMm, plotPath);

fprintf("\nSweep completed.\n");
fprintf("Stable cases: %d / %d\n", nnz(sweepResults.stable), height(sweepResults));
fprintf("CSV results: %s\n", csvPath);
fprintf("Summary: %s\n", summaryPath);
fprintf("Worst-case plot: %s\n", plotPath);

assignin("base", "sweepResults", sweepResults);
assignin("base", "worstCase", worstCase);

%% Local functions
function metrics = calculateMetrics(simOut, zLimitMm, zHitRatio, zTolMm, zdotTol, satRatioLimit)
    z = getSignal(simOut, "z_axial");
    zdot = getSignal(simOut, "zdot_axial");
    icRef = getSignal(simOut, "ic_ref");
    icActual = getSignal(simOut, "ic_actual");
    uAmp = getSignal(simOut, "u_amp");
    Fm = getSignal(simOut, "Fm_axial");

    t = z.Time(:);
    zMm = squeeze(z.Data) * 1000;
    zdotData = squeeze(zdot.Data);
    icRefData = squeeze(icRef.Data);
    icActualData = squeeze(icActual.Data);
    uData = squeeze(uAmp.Data);
    FmData = squeeze(Fm.Data);

    icMax = evalin("base", "ic_max");
    Udc = evalin("base", "Udc");

    maxAbsZMm = max(abs(zMm));
    finalZMm = zMm(end);
    maxAbsZdot = max(abs(zdotData));
    finalZdot = zdotData(end);
    maxAbsIcRef = max(abs(icRefData));
    maxAbsIcActual = max(abs(icActualData));
    maxAbsCurrentTrackingError = max(abs(icRefData - icActualData));
    maxAbsU = max(abs(uData));
    maxFmKn = max(FmData) / 1000;
    finalFmKn = FmData(end) / 1000;

    voltageSatRatio = mean(abs(uData) >= 0.999 * Udc);
    currentRefSatRatio = mean(abs(icRefData) >= 0.999 * icMax);
    hitZLimit = maxAbsZMm >= zHitRatio * zLimitMm;
    voltageSaturatedLong = voltageSatRatio >= satRatioLimit;
    currentSaturatedLong = currentRefSatRatio >= satRatioLimit;

    settledMask = abs(zMm) < zTolMm & abs(zdotData) < zdotTol;
    settlingTime = NaN;
    for k = 1:numel(t)
        if all(settledMask(k:end))
            settlingTime = t(k);
            break;
        end
    end

    stable = ~hitZLimit ...
        && abs(finalZMm) < zTolMm ...
        && abs(finalZdot) < zdotTol ...
        && ~voltageSaturatedLong ...
        && ~currentSaturatedLong;

    reasons = strings(0, 1);
    if hitZLimit
        reasons(end + 1) = "hit_z_limit";
    end
    if abs(finalZMm) >= zTolMm
        reasons(end + 1) = "final_z_not_centered";
    end
    if abs(finalZdot) >= zdotTol
        reasons(end + 1) = "final_zdot_not_zero";
    end
    if voltageSaturatedLong
        reasons(end + 1) = "voltage_saturated_long";
    end
    if currentSaturatedLong
        reasons(end + 1) = "current_ref_saturated_long";
    end
    if isempty(reasons)
        failureReason = "";
    else
        failureReason = strjoin(reasons, ";");
    end

    metrics = struct( ...
        "max_abs_z_mm", maxAbsZMm, ...
        "final_z_mm", finalZMm, ...
        "settling_time_s", settlingTime, ...
        "max_abs_zdot_mps", maxAbsZdot, ...
        "final_zdot_mps", finalZdot, ...
        "max_abs_ic_ref_A", maxAbsIcRef, ...
        "max_abs_ic_actual_A", maxAbsIcActual, ...
        "max_abs_current_tracking_error_A", maxAbsCurrentTrackingError, ...
        "max_abs_u_V", maxAbsU, ...
        "voltage_sat_ratio", voltageSatRatio, ...
        "current_ref_sat_ratio", currentRefSatRatio, ...
        "max_Fm_kN", maxFmKn, ...
        "final_Fm_kN", finalFmKn, ...
        "hit_z_limit", hitZLimit, ...
        "voltage_saturated_long", voltageSaturatedLong, ...
        "current_saturated_long", currentSaturatedLong, ...
        "stable", stable, ...
        "failure_reason", failureReason ...
        );
end

function metrics = failedMetrics(reason)
    metrics = struct( ...
        "max_abs_z_mm", NaN, ...
        "final_z_mm", NaN, ...
        "settling_time_s", NaN, ...
        "max_abs_zdot_mps", NaN, ...
        "final_zdot_mps", NaN, ...
        "max_abs_ic_ref_A", NaN, ...
        "max_abs_ic_actual_A", NaN, ...
        "max_abs_current_tracking_error_A", NaN, ...
        "max_abs_u_V", NaN, ...
        "voltage_sat_ratio", NaN, ...
        "current_ref_sat_ratio", NaN, ...
        "max_Fm_kN", NaN, ...
        "final_Fm_kN", NaN, ...
        "hit_z_limit", false, ...
        "voltage_saturated_long", false, ...
        "current_saturated_long", false, ...
        "stable", false, ...
        "failure_reason", reason ...
        );
end

function sig = getSignal(simOut, varName)
    try
        sig = simOut.get(varName);
    catch
        sig = evalin("base", varName);
    end
end

function writeSummary(pathName, sweepResults, worstCase)
    fid = fopen(pathName, "w");
    cleanupObj = onCleanup(@() fclose(fid));

    fprintf(fid, "AMB axial PID + R-L coil + voltage limit parameter sweep summary\n");
    fprintf(fid, "Generated: %s\n\n", datestr(now));
    fprintf(fid, "Total cases: %d\n", height(sweepResults));
    fprintf(fid, "Stable cases: %d\n", nnz(sweepResults.stable));
    fprintf(fid, "Unstable / failed cases: %d\n\n", nnz(~sweepResults.stable));

    fprintf(fid, "Worst case selected by combined severity score:\n");
    fprintf(fid, "case_id = %d\n", worstCase.case_id);
    fprintf(fid, "m = %.0f kg, L = %.3g mH, Udc = %.3g V, z0 = %.3g mm\n", ...
        worstCase.m_kg, worstCase.L_mH, worstCase.Udc_V, worstCase.z0_mm);
    fprintf(fid, "max_abs_z = %.6g mm\n", worstCase.metrics.max_abs_z_mm);
    fprintf(fid, "max_abs_current_tracking_error = %.6g A\n", worstCase.metrics.max_abs_current_tracking_error_A);
    fprintf(fid, "max_abs_u = %.6g V\n", worstCase.metrics.max_abs_u_V);
    fprintf(fid, "stable = %d\n", worstCase.metrics.stable);
    fprintf(fid, "failure_reason = %s\n", worstCase.metrics.failure_reason);
end

function plotWorstCase(worstCase, zLimitMm, plotPath)
    simOut = worstCase.simOut;
    z = getSignal(simOut, "z_axial");
    zdot = getSignal(simOut, "zdot_axial");
    icRef = getSignal(simOut, "ic_ref");
    icActual = getSignal(simOut, "ic_actual");
    uAmp = getSignal(simOut, "u_amp");
    Fm = getSignal(simOut, "Fm_axial");

    Udc = worstCase.Udc_V;

    fig = figure("Name", "Worst-case AMB axial response", "Color", "w");
    tiledlayout(5, 1);

    nexttile;
    plot(z.Time, squeeze(z.Data) * 1000, "LineWidth", 1.2);
    grid on;
    yline(zLimitMm, "--r", "protection +");
    yline(-zLimitMm, "--r", "protection -");
    yline(0, ":k", "center");
    ylabel("z / mm");
    title(sprintf("Worst case %d: m=%.0f kg, L=%.3g mH, Udc=%.3g V, z0=%.3g mm", ...
        worstCase.case_id, worstCase.m_kg, worstCase.L_mH, worstCase.Udc_V, worstCase.z0_mm));

    nexttile;
    plot(zdot.Time, squeeze(zdot.Data), "LineWidth", 1.2);
    grid on;
    ylabel("zdot / m/s");

    nexttile;
    plot(icRef.Time, squeeze(icRef.Data), "--", "LineWidth", 1.1);
    hold on;
    plot(icActual.Time, squeeze(icActual.Data), "LineWidth", 1.2);
    grid on;
    ylabel("i / A");
    legend("ic ref", "ic actual", "Location", "best");

    nexttile;
    plot(uAmp.Time, squeeze(uAmp.Data), "LineWidth", 1.2);
    grid on;
    yline(Udc, "--r", "+Udc");
    yline(-Udc, "--r", "-Udc");
    ylabel("u / V");

    nexttile;
    plot(Fm.Time, squeeze(Fm.Data) / 1000, "LineWidth", 1.2);
    grid on;
    ylabel("Fm / kN");
    xlabel("Time / s");

    exportgraphics(fig, plotPath, "Resolution", 200);
end
