% analyze_AMB_Axial_ParamSweep_Results_R2024b.m
% Analyze the CSV produced by:
% run_AMB_Axial_PID_RLCoil_VLimit_ParamSweep_R2024b.m
%
% This script does not run Simulink. It reads the 81-case sweep result table,
% summarizes stability and sensitivity, and exports analysis tables/figures.

clear; clc;

resultsDir = fullfile(pwd, "results");
analysisDir = fullfile(resultsDir, "analysis");
csvPath = fullfile(resultsDir, "AMB_Axial_PID_RLCoil_ParamSweep_Results.csv");

if ~isfile(csvPath)
    error("Sweep CSV not found: %s\nRun run_AMB_Axial_PID_RLCoil_VLimit_ParamSweep_R2024b first.", csvPath);
end

if ~exist(analysisDir, "dir")
    mkdir(analysisDir);
end

T = readtable(csvPath, "TextType", "string");

requiredVars = [
    "case_id"
    "m_kg"
    "L_mH"
    "Udc_V"
    "z0_mm"
    "max_abs_z_mm"
    "settling_time_s"
    "max_abs_current_tracking_error_A"
    "max_abs_u_V"
    "voltage_sat_ratio"
    "current_ref_sat_ratio"
    "stable"
    "failure_reason"
    ];

missingVars = setdiff(requiredVars, string(T.Properties.VariableNames));
if ~isempty(missingVars)
    error("CSV is missing required columns: %s", strjoin(missingVars, ", "));
end

fprintf("Loaded %d sweep cases from:\n%s\n\n", height(T), csvPath);

%% Basic summary
totalCases = height(T);
stableCount = nnz(T.stable);
unstableCount = totalCases - stableCount;

voltageSatCases = nnz(T.voltage_sat_ratio > 0);
longVoltageSatCases = nnz(T.voltage_sat_ratio >= 0.05);
currentSatCases = nnz(T.current_ref_sat_ratio > 0);
longCurrentSatCases = nnz(T.current_ref_sat_ratio >= 0.05);

fprintf("Total cases: %d\n", totalCases);
fprintf("Stable cases: %d\n", stableCount);
fprintf("Unstable / failed cases: %d\n", unstableCount);
fprintf("Cases with any voltage saturation: %d\n", voltageSatCases);
fprintf("Cases with voltage saturation ratio >= 5%%: %d\n", longVoltageSatCases);
fprintf("Cases with any current-reference saturation: %d\n", currentSatCases);
fprintf("Cases with current-reference saturation ratio >= 5%%: %d\n\n", longCurrentSatCases);

%% Grouped sensitivity summaries
summaryByMass = groupsummary(T, "m_kg", ["mean", "max"], ...
    ["max_abs_z_mm", "settling_time_s", "max_abs_current_tracking_error_A", "max_abs_u_V", "voltage_sat_ratio"]);
summaryByL = groupsummary(T, "L_mH", ["mean", "max"], ...
    ["max_abs_z_mm", "settling_time_s", "max_abs_current_tracking_error_A", "max_abs_u_V", "voltage_sat_ratio"]);
summaryByUdc = groupsummary(T, "Udc_V", ["mean", "max"], ...
    ["max_abs_z_mm", "settling_time_s", "max_abs_current_tracking_error_A", "max_abs_u_V", "voltage_sat_ratio"]);
summaryByZ0 = groupsummary(T, "z0_mm", ["mean", "max"], ...
    ["max_abs_z_mm", "settling_time_s", "max_abs_current_tracking_error_A", "max_abs_u_V", "voltage_sat_ratio"]);

writeTable(summaryByMass, analysisDir, "summary_by_mass.csv");
writeTable(summaryByL, analysisDir, "summary_by_Lcoil.csv");
writeTable(summaryByUdc, analysisDir, "summary_by_Udc.csv");
writeTable(summaryByZ0, analysisDir, "summary_by_z0.csv");

%% Identify limiting cases
[~, idxMaxZ] = max(T.max_abs_z_mm);
[~, idxMaxTrackErr] = max(T.max_abs_current_tracking_error_A);
[~, idxMaxVoltage] = max(T.max_abs_u_V);
[~, idxSlowest] = max(T.settling_time_s);

limitingCases = T(unique([idxMaxZ; idxMaxTrackErr; idxMaxVoltage; idxSlowest]), :);
writeTable(limitingCases, analysisDir, "limiting_cases.csv");

%% Engineering voltage recommendation
% A Udc level is considered acceptable when all cases at that voltage are stable,
% voltage saturation ratio remains below 5%, and current reference saturation
% ratio remains below 5%.
UdcLevels = unique(T.Udc_V);
udcValues = zeros(numel(UdcLevels), 1);
allStableValues = false(numel(UdcLevels), 1);
maxVoltageSatRatioValues = zeros(numel(UdcLevels), 1);
maxCurrentSatRatioValues = zeros(numel(UdcLevels), 1);
maxTrackingErrorValues = zeros(numel(UdcLevels), 1);
maxZValues = zeros(numel(UdcLevels), 1);
meanSettlingValues = zeros(numel(UdcLevels), 1);
acceptableValues = false(numel(UdcLevels), 1);

for k = 1:numel(UdcLevels)
    u = UdcLevels(k);
    rows = T(T.Udc_V == u, :);
    allStable = all(rows.stable);
    maxVoltageSatRatio = max(rows.voltage_sat_ratio);
    maxCurrentSatRatio = max(rows.current_ref_sat_ratio);
    maxTrackingError = max(rows.max_abs_current_tracking_error_A);
    maxZ = max(rows.max_abs_z_mm);
    meanSettling = mean(rows.settling_time_s, "omitnan");
    acceptable = allStable && maxVoltageSatRatio < 0.05 && maxCurrentSatRatio < 0.05;

    udcValues(k) = u;
    allStableValues(k) = allStable;
    maxVoltageSatRatioValues(k) = maxVoltageSatRatio;
    maxCurrentSatRatioValues(k) = maxCurrentSatRatio;
    maxTrackingErrorValues(k) = maxTrackingError;
    maxZValues(k) = maxZ;
    meanSettlingValues(k) = meanSettling;
    acceptableValues(k) = acceptable;
end

udcRecommendationRows = table( ...
    udcValues, ...
    allStableValues, ...
    maxVoltageSatRatioValues, ...
    maxCurrentSatRatioValues, ...
    maxTrackingErrorValues, ...
    maxZValues, ...
    meanSettlingValues, ...
    acceptableValues, ...
    'VariableNames', {'Udc_V', 'all_stable', 'max_voltage_sat_ratio', 'max_current_ref_sat_ratio', ...
    'max_tracking_error_A', 'max_abs_z_mm', 'mean_settling_time_s', 'acceptable'} ...
    );

writeTable(udcRecommendationRows, analysisDir, "udc_recommendation_table.csv");

acceptableRows = udcRecommendationRows(udcRecommendationRows.acceptable, :);
if isempty(acceptableRows)
    recommendedUdc = NaN;
    recommendationText = "No scanned Udc level fully satisfies the acceptance criteria. Add higher voltage levels or retune the current loop.";
else
    recommendedUdc = min(acceptableRows.Udc_V);
    recommendationText = "Minimum acceptable scanned Udc = " + string(recommendedUdc) + " V. Use the next higher practical voltage rating as engineering margin.";
end

%% Figures
makeFigure_MaxVoltageByUdc(T, fullfile(analysisDir, "max_voltage_by_Udc.png"));
makeFigure_TrackingErrorByL(T, fullfile(analysisDir, "tracking_error_by_Lcoil.png"));
makeFigure_MaxZByMassAndZ0(T, fullfile(analysisDir, "max_z_by_mass_z0.png"));
makeFigure_StabilityMap(T, fullfile(analysisDir, "stability_map.png"));

%% Text report
reportPath = fullfile(analysisDir, "AMB_Axial_ParamSweep_Analysis_Report.txt");
fid = fopen(reportPath, "w");
cleanupObj = onCleanup(@() fclose(fid));

fprintf(fid, "AMB axial PID + R-L coil + voltage limit sweep analysis\n");
fprintf(fid, "Generated: %s\n\n", datestr(now));
fprintf(fid, "Input CSV: %s\n\n", csvPath);
fprintf(fid, "Total cases: %d\n", totalCases);
fprintf(fid, "Stable cases: %d\n", stableCount);
fprintf(fid, "Unstable / failed cases: %d\n", unstableCount);
fprintf(fid, "Cases with any voltage saturation: %d\n", voltageSatCases);
fprintf(fid, "Cases with voltage saturation ratio >= 5%%: %d\n", longVoltageSatCases);
fprintf(fid, "Cases with any current-reference saturation: %d\n", currentSatCases);
fprintf(fid, "Cases with current-reference saturation ratio >= 5%%: %d\n\n", longCurrentSatCases);

fprintf(fid, "Limiting cases:\n");
writeCase(fid, "Maximum displacement", T(idxMaxZ, :));
writeCase(fid, "Maximum current tracking error", T(idxMaxTrackErr, :));
writeCase(fid, "Maximum voltage demand", T(idxMaxVoltage, :));
writeCase(fid, "Slowest settling", T(idxSlowest, :));

fprintf(fid, "\nUdc recommendation:\n%s\n", recommendationText);

fprintf("\nAnalysis completed.\n");
fprintf("Analysis folder: %s\n", analysisDir);
fprintf("Report: %s\n", reportPath);
fprintf("Recommendation: %s\n", recommendationText);

assignin("base", "sweepAnalysisTable", T);
assignin("base", "summaryByMass", summaryByMass);
assignin("base", "summaryByL", summaryByL);
assignin("base", "summaryByUdc", summaryByUdc);
assignin("base", "summaryByZ0", summaryByZ0);
assignin("base", "udcRecommendationRows", udcRecommendationRows);
assignin("base", "recommendedUdc", recommendedUdc);

%% Local functions
function writeTable(tbl, folder, fileName)
    writetable(tbl, fullfile(folder, fileName));
end

function writeCase(fid, label, row)
    fprintf(fid, "%s:\n", label);
    fprintf(fid, "  case_id = %d\n", row.case_id);
    fprintf(fid, "  m = %.0f kg, L = %.3g mH, Udc = %.3g V, z0 = %.3g mm\n", ...
        row.m_kg, row.L_mH, row.Udc_V, row.z0_mm);
    fprintf(fid, "  max_abs_z = %.6g mm\n", row.max_abs_z_mm);
    fprintf(fid, "  settling_time = %.6g s\n", row.settling_time_s);
    fprintf(fid, "  max_tracking_error = %.6g A\n", row.max_abs_current_tracking_error_A);
    fprintf(fid, "  max_abs_u = %.6g V\n", row.max_abs_u_V);
    fprintf(fid, "  voltage_sat_ratio = %.6g\n", row.voltage_sat_ratio);
    fprintf(fid, "  stable = %d\n", row.stable);
    fprintf(fid, "  failure_reason = %s\n\n", row.failure_reason);
end

function makeFigure_MaxVoltageByUdc(T, outPath)
    fig = figure("Name", "Max voltage by Udc", "Color", "w");
    boxchart(categorical(T.Udc_V), T.max_abs_u_V);
    grid on;
    xlabel("Udc / V");
    ylabel("max |u| / V");
    title("Power amplifier voltage usage by Udc level");
    exportgraphics(fig, outPath, "Resolution", 200);
end

function makeFigure_TrackingErrorByL(T, outPath)
    fig = figure("Name", "Tracking error by coil inductance", "Color", "w");
    boxchart(categorical(T.L_mH), T.max_abs_current_tracking_error_A);
    grid on;
    xlabel("L_coil / mH");
    ylabel("max |ic_ref - ic_actual| / A");
    title("Current tracking error sensitivity to coil inductance");
    exportgraphics(fig, outPath, "Resolution", 200);
end

function makeFigure_MaxZByMassAndZ0(T, outPath)
    fig = figure("Name", "Max displacement by mass and initial displacement", "Color", "w");
    scatter(T.z0_mm, T.max_abs_z_mm, 70, T.m_kg, "filled");
    grid on;
    xlabel("initial displacement z0 / mm");
    ylabel("max |z| / mm");
    title("Maximum displacement by mass and initial displacement");
    cb = colorbar;
    cb.Label.String = "m / kg";
    exportgraphics(fig, outPath, "Resolution", 200);
end

function makeFigure_StabilityMap(T, outPath)
    fig = figure("Name", "Stability map", "Color", "w");
    tiledlayout(1, 3);
    UdcLevels = unique(T.Udc_V);
    for k = 1:numel(UdcLevels)
        nexttile;
        rows = T(T.Udc_V == UdcLevels(k), :);
        scatter(rows.L_mH, rows.m_kg, 80, rows.stable, "filled");
        grid on;
        xlabel("L_coil / mH");
        ylabel("m / kg");
        title("Udc = " + string(UdcLevels(k)) + " V");
        caxis([0 1]);
    end
    exportgraphics(fig, outPath, "Resolution", 200);
end
