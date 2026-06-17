% run_AMB_Radial_2DOF_RLCoil_VLimit_ParamSweep_R2024b.m
% Step 4 engineering parameter sweep: 81 radial AMB cases.
% speed: 6500 / 9000 / 13000 rpm
% residual unbalance: 441 / 882 / 1764 g*mm
% coil inductance: 10 / 20 / 40 mH
% amplifier voltage limit: 80 / 120 / 200 V

clear; clc;

model = "AMB_Radial_2DOF_FixedSpeedUnbalance_RLCoil_VLimit_R2024b";
run("build_AMB_Radial_2DOF_FixedSpeedUnbalance_RLCoil_VLimit_R2024b.m");

% The standalone builder starts with clear; restore sweep-script variables.
model = "AMB_Radial_2DOF_FixedSpeedUnbalance_RLCoil_VLimit_R2024b";
if ~bdIsLoaded(model), load_system(model); end

resultsDir = fullfile(pwd, "results", "radial_RLCoil_sweep");
if ~exist(resultsDir, "dir"), mkdir(resultsDir); end

%% Sweep definition and fixed acceptance thresholds
speedList = [6500 9000 13000];
unbalanceList = [441 882 1764];
LList = [10e-3 20e-3 40e-3];
UdcList = [80 120 200];

warningRadiusMm = 0.30;
irMax = evalin("base", "ir_max");
KiCur = evalin("base", "Ki_cur");
satRatioLimit = 0.05;
tStop = 0.5;

totalCases = numel(speedList)*numel(unbalanceList)*numel(LList)*numel(UdcList);
results(totalCases,1) = emptyResult();
caseId = 0;

fprintf("Running %d radial R-L coil sweep cases ...\n", totalCases);

for speedCase = speedList
    for unbalanceCase = unbalanceList
        for LCase = LList
            for UdcCase = UdcList
                caseId = caseId + 1;
                omegaCase = speedCase*2*pi/60;
                rotationFrequencyCase = speedCase/60;
                forceAmplitudeCase = unbalanceCase*1e-6*omegaCase^2;

                simIn = Simulink.SimulationInput(model);
                simIn = simIn.setModelParameter("StopTime", num2str(tStop));
                simIn = simIn.setVariable("speed_rpm", speedCase);
                simIn = simIn.setVariable("omega", omegaCase);
                simIn = simIn.setVariable("rotation_frequency", rotationFrequencyCase);
                simIn = simIn.setVariable("unbalance_gmm", unbalanceCase);
                simIn = simIn.setVariable("unbalance_kgm", unbalanceCase*1e-6);
                simIn = simIn.setVariable("unbalance_force_amplitude", forceAmplitudeCase);
                simIn = simIn.setVariable("L_coil", LCase);
                simIn = simIn.setVariable("Udc", UdcCase);
                simIn = simIn.setVariable("u_int_max", UdcCase);
                simIn = simIn.setVariable("ierr_int_limit", UdcCase/KiCur);

                fprintf("Case %02d/%02d: %g rpm, U=%g g*mm, L=%g mH, Udc=%g V ... ", ...
                    caseId, totalCases, speedCase, unbalanceCase, LCase*1e3, UdcCase);
                try
                    simOut = sim(simIn);
                    metrics = calculateMetrics(simOut, warningRadiusMm, irMax, UdcCase, ...
                        rotationFrequencyCase, satRatioLimit, tStop);
                    failureReason = "";
                    fprintf("stable=%d\n", metrics.stable);
                catch ME
                    metrics = failedMetrics();
                    failureReason = "sim_error: " + string(ME.message);
                    fprintf("failed\n");
                end

                results(caseId) = struct( ...
                    "Case_ID", caseId, ...
                    "Speed_rpm", speedCase, ...
                    "RotationFrequency_Hz", rotationFrequencyCase, ...
                    "Unbalance_gmm", unbalanceCase, ...
                    "UnbalanceForce_N", forceAmplitudeCase, ...
                    "L_mH", LCase*1e3, ...
                    "Udc_V", UdcCase, ...
                    "MaxRadius_mm", metrics.maxRadiusMm, ...
                    "SteadyRmsRadius_mm", metrics.steadyRmsRadiusMm, ...
                    "PeakCurrentRef_A", metrics.peakCurrentRefA, ...
                    "PeakCurrentActual_A", metrics.peakCurrentActualA, ...
                    "MaxTrackingError_A", metrics.maxTrackingErrorA, ...
                    "PeakVoltage_V", metrics.peakVoltageV, ...
                    "VoltageSatRatio", metrics.voltageSatRatio, ...
                    "CurrentRefSatRatio", metrics.currentRefSatRatio, ...
                    "DominantFrequency_Hz", metrics.dominantFrequencyHz, ...
                    "FrequencyErrorRatio", metrics.frequencyErrorRatio, ...
                    "Stable", metrics.stable, ...
                    "FailureReason", failureReason);
            end
        end
    end
end

%% Save detailed results and summary
sweepResults = struct2table(results);
csvPath = fullfile(resultsDir, "AMB_Radial_RLCoil_ParamSweep_Results.csv");
writetable(sweepResults, csvPath);

summaryPath = fullfile(resultsDir, "AMB_Radial_RLCoil_ParamSweep_Summary.txt");
writeSummary(summaryPath, sweepResults, warningRadiusMm, satRatioLimit);

fprintf("\nSweep completed.\n");
fprintf("Stable cases: %d / %d\n", nnz(sweepResults.Stable), height(sweepResults));
fprintf("CSV results: %s\n", csvPath);
fprintf("Summary: %s\n", summaryPath);

assignin("base", "radialSweepResults", sweepResults);

function r = emptyResult()
    r = struct("Case_ID",NaN,"Speed_rpm",NaN,"RotationFrequency_Hz",NaN, ...
        "Unbalance_gmm",NaN,"UnbalanceForce_N",NaN,"L_mH",NaN,"Udc_V",NaN, ...
        "MaxRadius_mm",NaN,"SteadyRmsRadius_mm",NaN,"PeakCurrentRef_A",NaN, ...
        "PeakCurrentActual_A",NaN,"MaxTrackingError_A",NaN,"PeakVoltage_V",NaN, ...
        "VoltageSatRatio",NaN,"CurrentRefSatRatio",NaN,"DominantFrequency_Hz",NaN, ...
        "FrequencyErrorRatio",NaN,"Stable",false,"FailureReason","");
end

function m = calculateMetrics(simOut, warningRadiusMm, irMax, Udc, rotationFrequency, satLimit, tStop)
    x = getSignal(simOut,"x_radial"); y = getSignal(simOut,"y_radial");
    r = getSignal(simOut,"radius_radial");
    ixr = getSignal(simOut,"ix_ref"); iyr = getSignal(simOut,"iy_ref");
    ixa = getSignal(simOut,"ix_actual"); iya = getSignal(simOut,"iy_actual");
    ux = getSignal(simOut,"ux_amp"); uy = getSignal(simOut,"uy_amp");

    t=x.Time(:); xd=squeeze(x.Data); rd=squeeze(r.Data);
    ixrd=squeeze(ixr.Data); iyrd=squeeze(iyr.Data);
    ixad=squeeze(ixa.Data); iyad=squeeze(iya.Data);
    uxd=squeeze(ux.Data); uyd=squeeze(uy.Data);
    steady=t>=tStop-0.2;

    m.maxRadiusMm=max(rd)*1e3;
    m.steadyRmsRadiusMm=sqrt(mean(rd(steady).^2))*1e3;
    m.peakCurrentRefA=max([abs(ixrd);abs(iyrd)]);
    m.peakCurrentActualA=max([abs(ixad);abs(iyad)]);
    m.maxTrackingErrorA=max([abs(ixrd-ixad);abs(iyrd-iyad)]);
    m.peakVoltageV=max([abs(uxd);abs(uyd)]);
    m.voltageSatRatio=mean((abs(uxd)>=0.999*Udc)|(abs(uyd)>=0.999*Udc));
    m.currentRefSatRatio=mean((abs(ixrd)>=0.999*irMax)|(abs(iyrd)>=0.999*irMax));

    ts=t(steady); xs=xd(steady)-mean(xd(steady)); fs=1/median(diff(ts));
    n=numel(xs); f=(0:n-1)'*fs/n; a=abs(fft(xs)); mask=f>0 & f<=fs/2;
    fp=f(mask); ap=a(mask); [~,k]=max(ap); m.dominantFrequencyHz=fp(k);
    m.frequencyErrorRatio=abs(m.dominantFrequencyHz-rotationFrequency)/rotationFrequency;
    m.stable=m.maxRadiusMm<warningRadiusMm && m.voltageSatRatio<satLimit && ...
        m.currentRefSatRatio<satLimit && m.frequencyErrorRatio<0.02;
end

function m = failedMetrics()
    m=struct("maxRadiusMm",NaN,"steadyRmsRadiusMm",NaN,"peakCurrentRefA",NaN, ...
        "peakCurrentActualA",NaN,"maxTrackingErrorA",NaN,"peakVoltageV",NaN, ...
        "voltageSatRatio",NaN,"currentRefSatRatio",NaN,"dominantFrequencyHz",NaN, ...
        "frequencyErrorRatio",NaN,"stable",false);
end

function writeSummary(path, T, warningRadiusMm, satLimit)
    fid=fopen(path,"w"); cleanup=onCleanup(@()fclose(fid));
    fprintf(fid,"Radial 2-DOF AMB R-L Coil Parameter Sweep Summary\n");
    fprintf(fid,"Date: 2026-06-05\n\n");
    fprintf(fid,"Total cases: %d\nStable cases: %d\nFailed cases: %d\n\n", ...
        height(T),nnz(T.Stable),nnz(~T.Stable));
    fprintf(fid,"Acceptance: max radius < %.3f mm, voltage/current-reference saturation ratio < %.1f%%, frequency error < 2%%.\n\n", ...
        warningRadiusMm,satLimit*100);
    [v,radiusIndex]=max(T.MaxRadius_mm); fprintf(fid,"Maximum radius: %.9g mm, case %d\n",v,T.Case_ID(radiusIndex));
    [v,i]=max(T.SteadyRmsRadius_mm); fprintf(fid,"Maximum steady RMS radius: %.9g mm, case %d\n",v,T.Case_ID(i));
    [v,i]=max(T.MaxTrackingError_A); fprintf(fid,"Maximum current tracking error: %.9g A, case %d\n",v,T.Case_ID(i));
    [v,i]=max(T.VoltageSatRatio); fprintf(fid,"Maximum voltage saturation ratio: %.9g%%, case %d\n",v*100,T.Case_ID(i));
    [v,i]=max(T.PeakCurrentActual_A); fprintf(fid,"Maximum actual current: %.9g A, case %d\n",v,T.Case_ID(i));
    fprintf(fid,"\nCase details for worst maximum radius:\n");
    fprintf(fid,"Case %d: speed=%g rpm, unbalance=%g g*mm, L=%g mH, Udc=%g V, stable=%d\n", ...
        T.Case_ID(radiusIndex),T.Speed_rpm(radiusIndex),T.Unbalance_gmm(radiusIndex), ...
        T.L_mH(radiusIndex),T.Udc_V(radiusIndex),T.Stable(radiusIndex));
end

function sig=getSignal(simOut,name)
    try, sig=simOut.get(name); catch, sig=evalin("base",name); end
end
