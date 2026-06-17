% verify_AMB_Radial_2DOF_ControlDirection_R2024b.m
% Step 2 verification for the radial 2-DOF AMB return-to-center model.
% Verifies X/Y control-current signs, magnetic-force signs, return direction,
% axis independence, and positive/negative response symmetry.

clear; clc;

model = "AMB_Radial_2DOF_ReturnToCenter_R2024b";
modelFile = model + ".slx";

if ~isfile(modelFile)
    error("Model file not found: %s. Run build_AMB_Radial_2DOF_ReturnToCenter_R2024b.m first.", modelFile);
end

load_system(model);

%% Model parameters retained from Step 1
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
xdot_init = 0;
ydot_init = 0;

warning_radius = 0.30e-3;
backup_clearance = 0.45e-3;
acceptance_radius = 0.95 * backup_clearance;
final_radius_limit = 0.02e-3;
t_stop = 0.5;

%% Step 2 directional test matrix
testOffset = 0.05e-3;
caseName = ["Positive X"; "Negative X"; "Positive Y"; "Negative Y"];
xInitial = [testOffset; -testOffset; 0; 0];
yInitial = [0; 0; testOffset; -testOffset];
activeAxis = ["X"; "X"; "Y"; "Y"];

nCases = numel(caseName);
initialCurrent = zeros(nCases, 1);
initialForce = zeros(nCases, 1);
initialAcceleration = zeros(nCases, 1);
activePositionAt2ms = zeros(nCases, 1);
maxCrossAxisPosition = zeros(nCases, 1);
maxRadius = zeros(nCases, 1);
finalRadius = zeros(nCases, 1);
peakCurrent = zeros(nCases, 1);
peakForce = zeros(nCases, 1);
currentSignPass = false(nCases, 1);
forceSignPass = false(nCases, 1);
returnDirectionPass = false(nCases, 1);
crossAxisPass = false(nCases, 1);
finalRadiusPass = false(nCases, 1);
maxRadiusPass = false(nCases, 1);

crossAxisLimit = 1e-9;       % m; axes are intentionally uncoupled in Step 2
returnCheckTime = 2e-3;      % s

caseSignals = cell(nCases, 1);

for caseIndex = 1:nCases
    simIn = Simulink.SimulationInput(model);
    simIn = simIn.setModelParameter("StopTime", num2str(t_stop));

    simIn = simIn.setVariable("m", m);
    simIn = simIn.setVariable("gr0", gr0);
    simIn = simIn.setVariable("ir0", ir0);
    simIn = simIn.setVariable("ir_max", ir_max);
    simIn = simIn.setVariable("Kr", Kr);
    simIn = simIn.setVariable("gap_reg", gap_reg);
    simIn = simIn.setVariable("Kp_r", Kp_r);
    simIn = simIn.setVariable("Ki_r", Ki_r);
    simIn = simIn.setVariable("Kd_r", Kd_r);
    simIn = simIn.setVariable("e_int_limit", e_int_limit);
    simIn = simIn.setVariable("x_ref", x_ref);
    simIn = simIn.setVariable("y_ref", y_ref);
    simIn = simIn.setVariable("x_init", xInitial(caseIndex));
    simIn = simIn.setVariable("y_init", yInitial(caseIndex));
    simIn = simIn.setVariable("xdot_init", xdot_init);
    simIn = simIn.setVariable("ydot_init", ydot_init);

    simOut = sim(simIn);

    xSignal = getSimulationSignal(simOut, "x_radial");
    ySignal = getSimulationSignal(simOut, "y_radial");
    ixSignal = getSimulationSignal(simOut, "ix_control");
    iySignal = getSimulationSignal(simOut, "iy_control");
    FxSignal = getSimulationSignal(simOut, "Fx_AMB");
    FySignal = getSimulationSignal(simOut, "Fy_AMB");
    radiusSignal = getSimulationSignal(simOut, "radius_radial");

    t = xSignal.Time;
    xData = squeeze(xSignal.Data);
    yData = squeeze(ySignal.Data);
    ixData = squeeze(ixSignal.Data);
    iyData = squeeze(iySignal.Data);
    FxData = squeeze(FxSignal.Data);
    FyData = squeeze(FySignal.Data);
    radiusData = squeeze(radiusSignal.Data);

    if activeAxis(caseIndex) == "X"
        activeInitialPosition = xInitial(caseIndex);
        activePosition = xData;
        crossAxisPosition = yData;
        activeCurrent = ixData;
        activeForce = FxData;
    else
        activeInitialPosition = yInitial(caseIndex);
        activePosition = yData;
        crossAxisPosition = xData;
        activeCurrent = iyData;
        activeForce = FyData;
    end

    [~, returnCheckIndex] = min(abs(t - returnCheckTime));

    initialCurrent(caseIndex) = activeCurrent(1);
    initialForce(caseIndex) = activeForce(1);
    initialAcceleration(caseIndex) = activeForce(1) / m;
    activePositionAt2ms(caseIndex) = activePosition(returnCheckIndex);
    maxCrossAxisPosition(caseIndex) = max(abs(crossAxisPosition));
    maxRadius(caseIndex) = max(radiusData);
    finalRadius(caseIndex) = radiusData(end);
    peakCurrent(caseIndex) = max(abs(activeCurrent));
    peakForce(caseIndex) = max(abs(activeForce));

    currentSignPass(caseIndex) = sign(initialCurrent(caseIndex)) == -sign(activeInitialPosition);
    forceSignPass(caseIndex) = sign(initialForce(caseIndex)) == -sign(activeInitialPosition);
    returnDirectionPass(caseIndex) = abs(activePositionAt2ms(caseIndex)) < abs(activeInitialPosition);
    crossAxisPass(caseIndex) = maxCrossAxisPosition(caseIndex) < crossAxisLimit;
    finalRadiusPass(caseIndex) = finalRadius(caseIndex) < final_radius_limit;
    maxRadiusPass(caseIndex) = maxRadius(caseIndex) < acceptance_radius;

    caseSignals{caseIndex} = struct( ...
        "t", t, "x", xData, "y", yData, ...
        "ix", ixData, "iy", iyData, "Fx", FxData, "Fy", FyData);
end

%% Positive/negative and X/Y symmetry checks
symmetryTolerance = 5e-3;   % 0.5 percent

xForceSymmetryError = relativeDifference(abs(initialForce(1)), abs(initialForce(2)));
yForceSymmetryError = relativeDifference(abs(initialForce(3)), abs(initialForce(4)));
xCurrentSymmetryError = relativeDifference(abs(initialCurrent(1)), abs(initialCurrent(2)));
yCurrentSymmetryError = relativeDifference(abs(initialCurrent(3)), abs(initialCurrent(4)));
xyForceSymmetryError = relativeDifference(abs(initialForce(1)), abs(initialForce(3)));

symmetryPass = all([
    xForceSymmetryError
    yForceSymmetryError
    xCurrentSymmetryError
    yCurrentSymmetryError
    xyForceSymmetryError
    ] < symmetryTolerance);

casePass = currentSignPass & forceSignPass & returnDirectionPass & ...
    crossAxisPass & finalRadiusPass & maxRadiusPass;
step2Pass = all(casePass) && symmetryPass;

results = table( ...
    caseName, activeAxis, xInitial*1e3, yInitial*1e3, ...
    initialCurrent, initialForce, initialAcceleration, ...
    activePositionAt2ms*1e3, maxCrossAxisPosition*1e3, ...
    maxRadius*1e3, finalRadius*1e3, peakCurrent, peakForce, ...
    currentSignPass, forceSignPass, returnDirectionPass, crossAxisPass, ...
    finalRadiusPass, maxRadiusPass, casePass, ...
    'VariableNames', { ...
    'Case', 'ActiveAxis', 'InitialX_mm', 'InitialY_mm', ...
    'InitialCurrent_A', 'InitialForce_N', 'InitialAcceleration_mps2', ...
    'ActivePositionAt2ms_mm', 'MaxCrossAxisPosition_mm', ...
    'MaxRadius_mm', 'FinalRadius_mm', 'PeakCurrent_A', 'PeakForce_N', ...
    'CurrentSignPass', 'ForceSignPass', 'ReturnDirectionPass', ...
    'CrossAxisPass', 'FinalRadiusPass', 'MaxRadiusPass', 'CasePass'});

disp(results);

fprintf("\nStep 2 symmetry checks\n");
fprintf("Positive/negative X force symmetry error = %.6g %%\n", xForceSymmetryError*100);
fprintf("Positive/negative Y force symmetry error = %.6g %%\n", yForceSymmetryError*100);
fprintf("Positive/negative X current symmetry error = %.6g %%\n", xCurrentSymmetryError*100);
fprintf("Positive/negative Y current symmetry error = %.6g %%\n", yCurrentSymmetryError*100);
fprintf("X/Y initial force symmetry error = %.6g %%\n", xyForceSymmetryError*100);
fprintf("Symmetry acceptance limit = %.3g %%; pass = %d\n", symmetryTolerance*100, symmetryPass);
fprintf("Overall Step 2 pass = %d\n", step2Pass);

%% Verification plots
figure("Name", "Radial AMB 2DOF Step 2 direction verification", "Color", "w");

subplot(2, 2, 1);
hold on;
for caseIndex = 1:nCases
    plot(caseSignals{caseIndex}.t, caseSignals{caseIndex}.x*1e3, "LineWidth", 1.2);
end
grid on; xlabel("Time / s"); ylabel("x / mm"); title("X displacement");
legend(caseName, "Location", "best");

subplot(2, 2, 2);
hold on;
for caseIndex = 1:nCases
    plot(caseSignals{caseIndex}.t, caseSignals{caseIndex}.y*1e3, "LineWidth", 1.2);
end
grid on; xlabel("Time / s"); ylabel("y / mm"); title("Y displacement");
legend(caseName, "Location", "best");

subplot(2, 2, 3);
hold on;
for caseIndex = 1:nCases
    plot(caseSignals{caseIndex}.t, caseSignals{caseIndex}.Fx/1e3, "LineWidth", 1.2);
end
grid on; xlabel("Time / s"); ylabel("Fx / kN"); title("X magnetic force");
legend(caseName, "Location", "best");

subplot(2, 2, 4);
hold on;
for caseIndex = 1:nCases
    plot(caseSignals{caseIndex}.t, caseSignals{caseIndex}.Fy/1e3, "LineWidth", 1.2);
end
grid on; xlabel("Time / s"); ylabel("Fy / kN"); title("Y magnetic force");
legend(caseName, "Location", "best");

if ~step2Pass
    error("Step 2 direction verification failed. Review the printed case results.");
end

function sig = getSimulationSignal(simOut, varName)
    try
        sig = simOut.get(varName);
    catch
        sig = evalin("base", varName);
    end
end

function value = relativeDifference(a, b)
    value = abs(a - b) / max([a, b, eps]);
end
