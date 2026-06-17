% build_AMB_Radial_4DOF_RigidRotor_BackupBearingContact_R2024b.m
% Step 4 for radial 4-DOF rigid-rotor AMB modeling.
% Model scope:
%   - rigid rotor center translation x/y and tilting theta_x/theta_y,
%   - front/rear radial AMB stations A/B,
%   - outer PID control, inner current PI loop, R-L coils,
%   - fixed-speed unbalance force and unbalance moment,
%   - amplifier voltage limit,
%   - backup-bearing radial contact at stations A/B.

clear; clc;
bdclose("all");

model = "AMB_Radial_4DOF_RigidRotor_BackupBearingContact_R2024b";
slxFile = model + ".slx";

if bdIsLoaded(model)
    set_param(model, "Dirty", "off");
    close_system(model, 0);
end
if isfile(slxFile)
    delete(slxFile);
end

%% 1. Preliminary design parameters
% Confirmed / inherited from the radial 2-DOF model.
m = 1200;                  % rotor mass, kg
gr0 = 0.8e-3;              % nominal radial air gap per side, m
ir0 = 10;                  % radial bias current, A
ir_max = 9;                % control current limit, A
Fr_peak = 6e3;             % target peak force per bearing station and axis, N
Kr = Fr_peak * gr0^2 / (ir0 + ir_max)^2;
gap_reg = 0.15 * gr0;

% New parameters introduced by 4-DOF rigid-rotor modeling.
Lb = 1.0;                  % front/rear bearing span, m, preliminary
zA = +Lb/2;                % front bearing station position, m
zB = -Lb/2;                % rear bearing station position, m
Jx = 80;                   % transverse inertia about X axis, kg*m^2, preliminary
Jy = 80;                   % transverse inertia about Y axis, kg*m^2, preliminary

% Bearing-station independent PID controller.
Kp_r = 2.5e4;              % A/m
Ki_r = 1.0e5;              % A/(m*s)
Kd_r = 250;                % A/(m/s)
i_int_max = 1.0;           % integral current contribution limit, A
e_int_limit = i_int_max / Ki_r;

% Protection and acceptance thresholds.
warning_radius = 0.30e-3;      % m
backup_clearance = 0.45e-3;    % m
acceptance_radius = 0.95 * backup_clearance;
final_station_radius_limit = 0.02e-3;
final_angle_limit = 0.02e-3;   % rad
t_stop = 0.5;

% Fixed-speed unbalance excitation for Step 2.
rpm = 13000;
omega_rad_s = 2*pi*rpm/60;
unbalance_gmm = 882;          % inherited 2-DOF baseline value
unbalance_kgm = unbalance_gmm * 1e-6;
z_unb = 0.20;                 % unbalance plane offset from rotor CG, m, preliminary
F_unb_amp = unbalance_kgm * omega_rad_s^2;
M_unb_amp = z_unb * F_unb_amp;

% R-L coil and amplifier parameters for Step 3.
Rcoil = 1.0;                % ohm
Lcoil = 20e-3;              % H
Udc = 120;                  % V
Kp_cur = 80;                % V/A
Ki_cur = 3000;              % V/(A*s)
v_int_limit = Udc / Ki_cur;

% Backup-bearing contact parameters.
K_contact = 5e8;             % contact stiffness, N/m, preliminary
zeta_contact = 0.20;         % contact damping ratio, preliminary
C_contact = 2*zeta_contact*sqrt(K_contact*m/2);

% Initial conditions are variables so validation cases can override them.
x_init = 0; y_init = 0;
xdot_init = 0; ydot_init = 0;
theta_x_init = 0; theta_y_init = 0;
theta_x_dot_init = 0; theta_y_dot_init = 0;

% Derived hand-check quantities.
force_per_current = 4 * Kr * ir0 / gr0^2;
negative_stiffness = 4 * Kr * ir0^2 / gr0^3;
minimum_Kp = negative_stiffness / force_per_current;

parameterNames = [
    "m","gr0","ir0","ir_max","Fr_peak","Kr","gap_reg", ...
    "Lb","zA","zB","Jx","Jy", ...
    "Kp_r","Ki_r","Kd_r","i_int_max","e_int_limit", ...
    "warning_radius","backup_clearance","acceptance_radius", ...
    "final_station_radius_limit","final_angle_limit", ...
    "x_init","y_init","xdot_init","ydot_init", ...
    "theta_x_init","theta_y_init","theta_x_dot_init","theta_y_dot_init", ...
    "force_per_current","negative_stiffness","minimum_Kp"];
parameterNames = [parameterNames, ...
    "rpm","omega_rad_s","unbalance_gmm","unbalance_kgm","z_unb","F_unb_amp","M_unb_amp", ...
    "Rcoil","Lcoil","Udc","Kp_cur","Ki_cur","v_int_limit", ...
    "K_contact","zeta_contact","C_contact"];
for parameterName = parameterNames
    assignin("base", parameterName, eval(parameterName));
end

%% 2. Create Simulink model
new_system(model);
open_system(model);
set_param(model, ...
    "StopTime", num2str(t_stop), ...
    "Solver", "ode15s", ...
    "RelTol", "1e-5", ...
    "AbsTol", "1e-8", ...
    "MaxStep", "1e-4", ...
    "SaveOutput", "on", ...
    "ReturnWorkspaceOutputs", "on");

%% 3. State integrators: q = [x, y, theta_x, theta_y]
addStateChain(model, "X", "xddot", "xdot", "x_cg", "xdot_init", "x_init", 80, 110);
addStateChain(model, "Y", "yddot", "ydot", "y_cg", "ydot_init", "y_init", 80, 260);
addStateChain(model, "ThetaX", "theta_x_ddot", "theta_x_dot", "theta_x", ...
    "theta_x_dot_init", "theta_x_init", 80, 410);
addStateChain(model, "ThetaY", "theta_y_ddot", "theta_y_dot", "theta_y", ...
    "theta_y_dot_init", "theta_y_init", 80, 560);

% Muxes for station kinematics.
add_block("simulink/Signal Routing/Mux", model + "/Position state mux", ...
    "Inputs", "4", "Position", [420 250 455 365]);
add_block("simulink/Signal Routing/Mux", model + "/Velocity state mux", ...
    "Inputs", "4", "Position", [420 420 455 535]);

add_line(model, "X position/1", "Position state mux/1", "autorouting", "on");
add_line(model, "Y position/1", "Position state mux/2", "autorouting", "on");
add_line(model, "ThetaX position/1", "Position state mux/3", "autorouting", "on");
add_line(model, "ThetaY position/1", "Position state mux/4", "autorouting", "on");

add_line(model, "X velocity/1", "Velocity state mux/1", "autorouting", "on");
add_line(model, "Y velocity/1", "Velocity state mux/2", "autorouting", "on");
add_line(model, "ThetaX velocity/1", "Velocity state mux/3", "autorouting", "on");
add_line(model, "ThetaY velocity/1", "Velocity state mux/4", "autorouting", "on");

%% 4. Bearing-station kinematics, control, and nonlinear force blocks
% q definitions:
%   xA = x + zA*theta_y, yA = y - zA*theta_x
%   xB = x + zB*theta_y, yB = y - zB*theta_x
stationConfigs = [
    struct("name","A", "z","zA", "xExpr","u(1)+zA*u(4)", "yExpr","u(2)-zA*u(3)", ...
           "xdotExpr","u(1)+zA*u(4)", "ydotExpr","u(2)-zA*u(3)", "row",80)
    struct("name","B", "z","zB", "xExpr","u(1)+zB*u(4)", "yExpr","u(2)-zB*u(3)", ...
           "xdotExpr","u(1)+zB*u(4)", "ydotExpr","u(2)-zB*u(3)", "row",440)
    ];

for stationIndex = 1:numel(stationConfigs)
    station = stationConfigs(stationIndex);
    addStationAxis(model, station.name, "X", station.xExpr, station.xdotExpr, station.row, 560);
    addStationAxis(model, station.name, "Y", station.yExpr, station.ydotExpr, station.row+145, 560);
end

%% 5. Fixed-speed unbalance excitation
add_block("simulink/Sources/Clock", model + "/Simulation time", ...
    "Position", [1040 700 1070 730]);
add_block("simulink/User-Defined Functions/Fcn", model + "/Unbalance Fx", ...
    "Expr", "F_unb_amp*cos(omega_rad_s*u)", ...
    "Position", [1110 675 1245 710]);
add_block("simulink/User-Defined Functions/Fcn", model + "/Unbalance Fy", ...
    "Expr", "F_unb_amp*sin(omega_rad_s*u)", ...
    "Position", [1110 725 1245 760]);
add_block("simulink/Math Operations/Gain", model + "/Unbalance Mx", ...
    "Gain", "-z_unb", ...
    "Position", [1285 725 1360 760]);
add_block("simulink/Math Operations/Gain", model + "/Unbalance My", ...
    "Gain", "z_unb", ...
    "Position", [1285 675 1360 710]);
add_line(model, "Simulation time/1", "Unbalance Fx/1", "autorouting", "on");
add_line(model, "Simulation time/1", "Unbalance Fy/1", "autorouting", "on");
add_line(model, "Unbalance Fy/1", "Unbalance Mx/1", "autorouting", "on");
add_line(model, "Unbalance Fx/1", "Unbalance My/1", "autorouting", "on");

%% 6. Backup-bearing radial contact at stations A/B
addContactStation(model, "A", "A X q", "A Y q", "A X qdot", "A Y qdot", 1450, 700);
addContactStation(model, "B", "B X q", "B Y q", "B X qdot", "B Y qdot", 1450, 840);

%% 7. Rigid-rotor force and moment balance
% Translational dynamics.
add_block("simulink/Math Operations/Sum", model + "/Sum Fx", ...
    "Inputs", "+++++", "Position", [1260 115 1295 205]);
add_block("simulink/Math Operations/Gain", model + "/1 over m x", ...
    "Gain", "1/m", "Position", [1335 115 1405 165]);
add_line(model, "A X AMB force/1", "Sum Fx/1", "autorouting", "on");
add_line(model, "B X AMB force/1", "Sum Fx/2", "autorouting", "on");
add_line(model, "Unbalance Fx/1", "Sum Fx/3", "autorouting", "on");
add_line(model, "A contact Fx/1", "Sum Fx/4", "autorouting", "on");
add_line(model, "B contact Fx/1", "Sum Fx/5", "autorouting", "on");
add_line(model, "Sum Fx/1", "1 over m x/1", "autorouting", "on");
add_line(model, "1 over m x/1", "X velocity/1", "autorouting", "on");

add_block("simulink/Math Operations/Sum", model + "/Sum Fy", ...
    "Inputs", "+++++", "Position", [1260 265 1295 355]);
add_block("simulink/Math Operations/Gain", model + "/1 over m y", ...
    "Gain", "1/m", "Position", [1335 265 1405 315]);
add_line(model, "A Y AMB force/1", "Sum Fy/1", "autorouting", "on");
add_line(model, "B Y AMB force/1", "Sum Fy/2", "autorouting", "on");
add_line(model, "Unbalance Fy/1", "Sum Fy/3", "autorouting", "on");
add_line(model, "A contact Fy/1", "Sum Fy/4", "autorouting", "on");
add_line(model, "B contact Fy/1", "Sum Fy/5", "autorouting", "on");
add_line(model, "Sum Fy/1", "1 over m y/1", "autorouting", "on");
add_line(model, "1 over m y/1", "Y velocity/1", "autorouting", "on");

% Rotational dynamics:
%   Jx*theta_x_ddot = -zA*FAy - zB*FBy
%   Jy*theta_y_ddot =  zA*FAx + zB*FBx
addMomentBranch(model, "A Y AMB force", "-zA", "A Fy moment about X", 1180, 405);
addMomentBranch(model, "B Y AMB force", "-zB", "B Fy moment about X", 1180, 455);
addMomentBranch(model, "A contact Fy", "-zA", "A contact Fy moment about X", 1180, 505);
addMomentBranch(model, "B contact Fy", "-zB", "B contact Fy moment about X", 1180, 555);
add_block("simulink/Math Operations/Sum", model + "/Sum Mx", ...
    "Inputs", "+++++", "Position", [1260 425 1295 515]);
add_block("simulink/Math Operations/Gain", model + "/1 over Jx", ...
    "Gain", "1/Jx", "Position", [1335 425 1405 475]);
add_line(model, "A Fy moment about X/1", "Sum Mx/1", "autorouting", "on");
add_line(model, "B Fy moment about X/1", "Sum Mx/2", "autorouting", "on");
add_line(model, "Unbalance Mx/1", "Sum Mx/3", "autorouting", "on");
add_line(model, "A contact Fy moment about X/1", "Sum Mx/4", "autorouting", "on");
add_line(model, "B contact Fy moment about X/1", "Sum Mx/5", "autorouting", "on");
add_line(model, "Sum Mx/1", "1 over Jx/1", "autorouting", "on");
add_line(model, "1 over Jx/1", "ThetaX velocity/1", "autorouting", "on");

addMomentBranch(model, "A X AMB force", "zA", "A Fx moment about Y", 1180, 555);
addMomentBranch(model, "B X AMB force", "zB", "B Fx moment about Y", 1180, 605);
addMomentBranch(model, "A contact Fx", "zA", "A contact Fx moment about Y", 1180, 655);
addMomentBranch(model, "B contact Fx", "zB", "B contact Fx moment about Y", 1180, 705);
add_block("simulink/Math Operations/Sum", model + "/Sum My", ...
    "Inputs", "+++++", "Position", [1260 575 1295 665]);
add_block("simulink/Math Operations/Gain", model + "/1 over Jy", ...
    "Gain", "1/Jy", "Position", [1335 575 1405 625]);
add_line(model, "A Fx moment about Y/1", "Sum My/1", "autorouting", "on");
add_line(model, "B Fx moment about Y/1", "Sum My/2", "autorouting", "on");
add_line(model, "Unbalance My/1", "Sum My/3", "autorouting", "on");
add_line(model, "A contact Fx moment about Y/1", "Sum My/4", "autorouting", "on");
add_line(model, "B contact Fx moment about Y/1", "Sum My/5", "autorouting", "on");
add_line(model, "Sum My/1", "1 over Jy/1", "autorouting", "on");
add_line(model, "1 over Jy/1", "ThetaY velocity/1", "autorouting", "on");

%% 8. Output monitors
addOutput(model, "X position", "x_cg", 160, 40);
addOutput(model, "Y position", "y_cg", 160, 190);
addOutput(model, "ThetaX position", "theta_x", 160, 340);
addOutput(model, "ThetaY position", "theta_y", 160, 490);

addOutput(model, "A X q", "x_A", 735, 30);
addOutput(model, "A Y q", "y_A", 735, 175);
addOutput(model, "B X q", "x_B", 735, 390);
addOutput(model, "B Y q", "y_B", 735, 535);

addOutput(model, "A X current actual", "i_Ax", 1005, 30);
addOutput(model, "A Y current actual", "i_Ay", 1005, 175);
addOutput(model, "B X current actual", "i_Bx", 1005, 390);
addOutput(model, "B Y current actual", "i_By", 1005, 535);

addOutput(model, "A X voltage saturation", "v_Ax", 1115, 30);
addOutput(model, "A Y voltage saturation", "v_Ay", 1115, 175);
addOutput(model, "B X voltage saturation", "v_Bx", 1115, 390);
addOutput(model, "B Y voltage saturation", "v_By", 1115, 535);

addOutput(model, "A X AMB force", "F_Ax", 1190, 30);
addOutput(model, "A Y AMB force", "F_Ay", 1190, 175);
addOutput(model, "B X AMB force", "F_Bx", 1190, 390);
addOutput(model, "B Y AMB force", "F_By", 1190, 535);
addOutput(model, "Unbalance Fx", "F_unb_x", 1290, 805);
addOutput(model, "Unbalance Fy", "F_unb_y", 1290, 850);
addOutput(model, "A contact Fx", "F_contact_Ax", 1640, 700);
addOutput(model, "A contact Fy", "F_contact_Ay", 1640, 740);
addOutput(model, "B contact Fx", "F_contact_Bx", 1640, 840);
addOutput(model, "B contact Fy", "F_contact_By", 1640, 880);

addRadiusMonitor(model, "A", "A X q", "A Y q", "r_A", 1450, 170);
addRadiusMonitor(model, "B", "B X q", "B Y q", "r_B", 1450, 520);

add_block("simulink/Sinks/Scope", model + "/4DOF response scope", ...
    "Position", [1635 300 1705 370]);
add_block("simulink/Signal Routing/Mux", model + "/Scope mux", ...
    "Inputs", "6", "Position", [1575 260 1610 400]);
add_line(model, "X position/1", "Scope mux/1", "autorouting", "on");
add_line(model, "Y position/1", "Scope mux/2", "autorouting", "on");
add_line(model, "ThetaX position/1", "Scope mux/3", "autorouting", "on");
add_line(model, "ThetaY position/1", "Scope mux/4", "autorouting", "on");
add_line(model, "A radius/1", "Scope mux/5", "autorouting", "on");
add_line(model, "B radius/1", "Scope mux/6", "autorouting", "on");
add_line(model, "Scope mux/1", "4DOF response scope/1", "autorouting", "on");

%% 8. Model notes
annotationText = strjoin([
    "Radial AMB 4-DOF rigid-rotor model - Step 4"
    "States: x, y, theta_x, theta_y and corresponding velocities"
    "Bearing stations: A at zA = +Lb/2, B at zB = -Lb/2"
    "Station displacement: x_i = x + z_i*theta_y, y_i = y - z_i*theta_x"
    "Dynamics: m*xddot=FAx+FBx; m*yddot=FAy+FBy"
    "Rotational dynamics: Jx*theta_x_ddot=-zA*FAy-zB*FBy; Jy*theta_y_ddot=zA*FAx+zB*FBx"
    "Fixed-speed unbalance: Fx=U*omega^2*cos(omega*t), Fy=U*omega^2*sin(omega*t)"
    "Unbalance moment: Mx=-z_unb*Fy, My=z_unb*Fx"
    "Current loop: outer PID current command -> inner PI -> voltage saturation -> R-L coil"
    "Coil equation: Lcoil*di/dt = v - Rcoil*i"
    "Backup-bearing contact: active only when station radius exceeds backup_clearance"
    "Contact force: normal stiffness plus radial damping, opposite radial displacement/velocity"
    "Preliminary parameters: Lb = " + string(Lb) + " m, Jx = Jy = " + string(Jx) + " kg*m^2"
    "Speed = " + string(rpm) + " rpm, U = " + string(unbalance_gmm) + " g*mm, z_unb = " + string(z_unb) + " m"
    "Rcoil = " + string(Rcoil) + " ohm, Lcoil = " + string(Lcoil) + " H, Udc = " + string(Udc) + " V"
    "K_contact = " + string(K_contact) + " N/m, zeta_contact = " + string(zeta_contact)
    ], newline);
add_block("built-in/Note", model + "/Model notes", ...
    "Text", annotationText, ...
    "Position", [40 735 850 860]);

save_system(model, slxFile);
fprintf("Created %s\n", slxFile);
fprintf("4DOF parameters: m=%.0f kg, Lb=%.3g m, zA=%.3g m, zB=%.3g m, Jx=%.3g kg*m^2, Jy=%.3g kg*m^2\n", ...
    m, Lb, zA, zB, Jx, Jy);
fprintf("AMB: gr0=%.3g mm, ir0=%.3g A, ir_max=%.3g A, Fr_peak=%.3g kN, Kr=%.6g\n", ...
    gr0*1e3, ir0, ir_max, Fr_peak/1e3, Kr);
fprintf("Controller: Kp=%.3g A/m, Ki=%.3g A/(m*s), Kd=%.3g A/(m/s)\n", Kp_r, Ki_r, Kd_r);
fprintf("Unbalance: rpm=%.0f, U=%.3g gmm, z_unb=%.3g m, F_amp=%.3g N, M_amp=%.3g N*m\n", ...
    rpm, unbalance_gmm, z_unb, F_unb_amp, M_unb_amp);
fprintf("Current loop: R=%.3g ohm, L=%.3g mH, Udc=%.3g V, Kp_cur=%.3g, Ki_cur=%.3g\n", ...
    Rcoil, Lcoil*1e3, Udc, Kp_cur, Ki_cur);
fprintf("Backup bearing: clearance=%.3g mm, K=%.3g N/m, zeta=%.3g, C=%.3g N*s/m\n", ...
    backup_clearance*1e3, K_contact, zeta_contact, C_contact);

%% 9. Validation cases for Step 4
resultsDir = fullfile(pwd, "results", "backup_bearing_contact_4dof");
if ~exist(resultsDir, "dir")
    mkdir(resultsDir);
end

cases = [
    struct("name","Normal_Unbalance_NoContact", "x",0, "y",0, "thx",0, "thy",0)
    struct("name","Initial_X_Contact_0p50mm", "x",0.50e-3, "y",0, "thx",0, "thy",0)
    ];

validationResults = table();
simOutputs = cell(numel(cases), 1);

for caseIndex = 1:numel(cases)
    c = cases(caseIndex);
    simIn = Simulink.SimulationInput(model);
    simIn = simIn.setVariable("x_init", c.x);
    simIn = simIn.setVariable("y_init", c.y);
    simIn = simIn.setVariable("theta_x_init", c.thx);
    simIn = simIn.setVariable("theta_y_init", c.thy);
    simIn = simIn.setVariable("xdot_init", 0);
    simIn = simIn.setVariable("ydot_init", 0);
    simIn = simIn.setVariable("theta_x_dot_init", 0);
    simIn = simIn.setVariable("theta_y_dot_init", 0);
    simIn = simIn.setModelParameter("StopTime", num2str(t_stop));

    simOut = sim(simIn);
    simOutputs{caseIndex} = simOut;
    metrics = calculateMetrics(simOut, acceptance_radius, final_station_radius_limit, final_angle_limit, ir_max);
    contactMetrics = calculateContactMetrics(simOut, backup_clearance);
    normalDynamicsPass = metrics.maxRA_mm < acceptance_radius*1e3 ...
        && metrics.maxRB_mm < acceptance_radius*1e3 ...
        && metrics.finalRA_mm < final_station_radius_limit*1e3 ...
        && metrics.finalRB_mm < final_station_radius_limit*1e3 ...
        && abs(metrics.finalThetaX_mrad) < final_angle_limit*1e3 ...
        && abs(metrics.finalThetaY_mrad) < final_angle_limit*1e3 ...
        && metrics.currentSatRatio < 0.05;
    if startsWith(string(c.name), "Initial")
        metrics.pass = contactMetrics.contactDetected ...
            && metrics.finalRA_mm < backup_clearance*1e3 ...
            && metrics.finalRB_mm < backup_clearance*1e3 ...
            && metrics.currentSatRatio < 0.05;
    else
        metrics.pass = ~contactMetrics.contactDetected && normalDynamicsPass;
    end

    row = table( ...
        string(c.name), c.x*1e3, c.y*1e3, c.thx*1e3, c.thy*1e3, ...
        metrics.maxRA_mm, metrics.maxRB_mm, metrics.finalRA_mm, metrics.finalRB_mm, ...
        metrics.finalThetaX_mrad, metrics.finalThetaY_mrad, ...
        metrics.peakCurrent_A, metrics.peakForce_N, metrics.currentSatRatio, ...
        contactMetrics.contactDetected, contactMetrics.maxPenetration_mm, contactMetrics.peakContactForce_N, metrics.pass, ...
        'VariableNames', {'Case','x0_mm','y0_mm','theta_x0_mrad','theta_y0_mrad', ...
        'max_rA_mm','max_rB_mm','final_rA_mm','final_rB_mm', ...
        'final_theta_x_mrad','final_theta_y_mrad','peak_current_A','peak_force_N','current_sat_ratio', ...
        'contact_detected','max_penetration_mm','peak_contact_force_N','pass'});
    validationResults = [validationResults; row]; %#ok<AGROW>

    fprintf("Case %-24s pass=%d, max rA=%.6g mm, max rB=%.6g mm, peak current=%.6g A\n", ...
        c.name, metrics.pass, metrics.maxRA_mm, metrics.maxRB_mm, metrics.peakCurrent_A);
end

csvPath = fullfile(resultsDir, "AMB_Radial_4DOF_BackupBearingContact_Validation.csv");
writetable(validationResults, csvPath);
assignin("base", "validationResults4DOF", validationResults);

fprintf("\nStep 4 backup-bearing contact validation summary\n");
disp(validationResults);
fprintf("Validation CSV: %s\n", csvPath);
fprintf("Overall Step 4 pass = %d\n", all(validationResults.pass));

plotValidationResults(simOutputs, cases, resultsDir, acceptance_radius);

%% 10. Parameter sweep is intentionally disabled in Step 4
runParameterSweep = false;
if runParameterSweep
% The Step 3 sweep code is retained for future contact-parameter robustness
% checks. It is not executed in this contact-boundary validation script.
rpmList = [8000, 13000, 18000];
unbalanceList_gmm = [882, 1764, 2646];
LcoilList_H = [10e-3, 20e-3, 40e-3];
UdcList_V = [80, 120, 160];

sweepResults = table();
sweepIndex = 0;
totalCases = numel(rpmList) * numel(unbalanceList_gmm) * numel(LcoilList_H) * numel(UdcList_V);

for rpmCase = rpmList
    omegaCase = 2*pi*rpmCase/60;
    for unbalanceCase_gmm = unbalanceList_gmm
        unbalanceCase_kgm = unbalanceCase_gmm * 1e-6;
        FCase = unbalanceCase_kgm * omegaCase^2;
        MCase = z_unb * FCase;
        for Lcase = LcoilList_H
            for UdcCase = UdcList_V
                sweepIndex = sweepIndex + 1;
                simIn = Simulink.SimulationInput(model);
                simIn = simIn.setVariable("rpm", rpmCase);
                simIn = simIn.setVariable("omega_rad_s", omegaCase);
                simIn = simIn.setVariable("unbalance_gmm", unbalanceCase_gmm);
                simIn = simIn.setVariable("unbalance_kgm", unbalanceCase_kgm);
                simIn = simIn.setVariable("F_unb_amp", FCase);
                simIn = simIn.setVariable("M_unb_amp", MCase);
                simIn = simIn.setVariable("Lcoil", Lcase);
                simIn = simIn.setVariable("Udc", UdcCase);
                simIn = simIn.setVariable("v_int_limit", UdcCase/Ki_cur);
                simIn = simIn.setVariable("x_init", 0);
                simIn = simIn.setVariable("y_init", 0);
                simIn = simIn.setVariable("theta_x_init", 0);
                simIn = simIn.setVariable("theta_y_init", 0);
                simIn = simIn.setVariable("xdot_init", 0);
                simIn = simIn.setVariable("ydot_init", 0);
                simIn = simIn.setVariable("theta_x_dot_init", 0);
                simIn = simIn.setVariable("theta_y_dot_init", 0);
                simIn = simIn.setModelParameter("StopTime", num2str(t_stop));

                simOut = sim(simIn);
                metrics = calculateMetrics(simOut, acceptance_radius, final_station_radius_limit, final_angle_limit, ir_max);
                voltageMetrics = calculateVoltageMetrics(simOut, UdcCase);

                row = table( ...
                    sweepIndex, rpmCase, unbalanceCase_gmm, Lcase*1e3, UdcCase, FCase, MCase, ...
                    metrics.maxRA_mm, metrics.maxRB_mm, max(metrics.maxRA_mm, metrics.maxRB_mm), ...
                    metrics.finalRA_mm, metrics.finalRB_mm, metrics.peakCurrent_A, voltageMetrics.peakVoltage_V, ...
                    metrics.currentSatRatio, voltageMetrics.voltageSatRatio, metrics.pass, ...
                    'VariableNames', {'CaseIndex','rpm','unbalance_gmm','Lcoil_mH','Udc_V','F_unb_amp_N','M_unb_amp_Nm', ...
                    'max_rA_mm','max_rB_mm','max_station_radius_mm','final_rA_mm','final_rB_mm', ...
                    'peak_current_A','peak_voltage_V','current_sat_ratio','voltage_sat_ratio','pass'});
                sweepResults = [sweepResults; row]; %#ok<AGROW>

                fprintf("Sweep %02d/%02d rpm=%5.0f U=%4.0f gmm L=%4.0f mH Udc=%3.0f V maxR=%.6g mm peakV=%.6g V pass=%d\n", ...
                    sweepIndex, totalCases, rpmCase, unbalanceCase_gmm, Lcase*1e3, UdcCase, ...
                    row.max_station_radius_mm, row.peak_voltage_V, row.pass);
            end
        end
    end
end

sweepCsvPath = fullfile(resultsDir, "AMB_Radial_4DOF_RLCoil_VLimit_ParamSweep_Results.csv");
writetable(sweepResults, sweepCsvPath);
assignin("base", "sweepResults4DOF_RLCoil", sweepResults);

stableRows = sweepResults(sweepResults.pass == true, :);
[~, worstRadiusIndex] = max(sweepResults.max_station_radius_mm);
[~, worstVoltageIndex] = max(sweepResults.peak_voltage_V);
summaryPath = fullfile(resultsDir, "AMB_Radial_4DOF_RLCoil_VLimit_ParamSweep_Summary.txt");
fid = fopen(summaryPath, "w");
fprintf(fid, "AMB radial 4DOF R-L coil voltage-limit parameter sweep summary\n");
fprintf(fid, "Generated: %s\n", string(datetime("now")));
fprintf(fid, "Total cases: %d\n", height(sweepResults));
fprintf(fid, "Passed cases: %d\n", height(stableRows));
fprintf(fid, "Failed cases: %d\n", height(sweepResults)-height(stableRows));
fprintf(fid, "Worst station radius case:\n");
dispRowToFile(fid, sweepResults(worstRadiusIndex, :));
fprintf(fid, "Worst voltage demand case:\n");
dispRowToFile(fid, sweepResults(worstVoltageIndex, :));
fclose(fid);

plotSweepSummary(sweepResults, resultsDir);

fprintf("Sweep CSV: %s\n", sweepCsvPath);
fprintf("Sweep summary: %s\n", summaryPath);
end

%% Local functions
function addStateChain(model, label, accelName, velocityName, positionName, velocityInit, positionInit, x0, y0)
    add_block("simulink/Continuous/Integrator", model + "/" + label + " velocity", ...
        "InitialCondition", velocityInit, ...
        "Position", [x0 y0 x0+45 y0+45]);
    add_block("simulink/Continuous/Integrator", model + "/" + label + " position", ...
        "InitialCondition", positionInit, ...
        "Position", [x0+100 y0 x0+145 y0+45]);
    add_line(model, label + " velocity/1", label + " position/1", "autorouting", "on");
end

function addStationAxis(model, station, axisName, qExpr, qdotExpr, y0, x0)
    blockPrefix = station + " " + axisName;
    lowerStation = lower(station);
    lowerAxis = lower(axisName);
    qVar = lowerAxis + "_" + station;

    add_block("simulink/User-Defined Functions/Fcn", model + "/" + blockPrefix + " q", ...
        "Expr", qExpr, ...
        "Position", [x0 y0 x0+95 y0+35]);
    add_block("simulink/User-Defined Functions/Fcn", model + "/" + blockPrefix + " qdot", ...
        "Expr", qdotExpr, ...
        "Position", [x0 y0+55 x0+95 y0+90]);
    add_line(model, "Position state mux/1", blockPrefix + " q/1", "autorouting", "on");
    add_line(model, "Velocity state mux/1", blockPrefix + " qdot/1", "autorouting", "on");

    add_block("simulink/Math Operations/Gain", model + "/" + blockPrefix + " error gain", ...
        "Gain", "-1", ...
        "Position", [x0+125 y0 x0+175 y0+35]);
    add_line(model, blockPrefix + " q/1", blockPrefix + " error gain/1", "autorouting", "on");

    add_block("simulink/Math Operations/Gain", model + "/" + blockPrefix + " Kp", ...
        "Gain", "Kp_r", ...
        "Position", [x0+210 y0-35 x0+280 y0+5]);
    add_block("simulink/Continuous/Integrator", model + "/" + blockPrefix + " error integral", ...
        "InitialCondition", "0", ...
        "LimitOutput", "on", ...
        "UpperSaturationLimit", "e_int_limit", ...
        "LowerSaturationLimit", "-e_int_limit", ...
        "Position", [x0+210 y0+20 x0+255 y0+65]);
    add_block("simulink/Math Operations/Gain", model + "/" + blockPrefix + " Ki", ...
        "Gain", "Ki_r", ...
        "Position", [x0+290 y0+20 x0+360 y0+65]);
    add_block("simulink/Math Operations/Gain", model + "/" + blockPrefix + " Kd", ...
        "Gain", "Kd_r", ...
        "Position", [x0+210 y0+80 x0+280 y0+120]);
    add_block("simulink/Math Operations/Sum", model + "/" + blockPrefix + " current command", ...
        "Inputs", "++-", ...
        "Position", [x0+395 y0+10 x0+430 y0+70]);
    add_block("simulink/Discontinuities/Saturation", model + "/" + blockPrefix + " current command limit", ...
        "UpperLimit", "ir_max", ...
        "LowerLimit", "-ir_max", ...
        "Position", [x0+465 y0+15 x0+545 y0+65]);

    add_line(model, blockPrefix + " error gain/1", blockPrefix + " Kp/1", "autorouting", "on");
    add_line(model, blockPrefix + " Kp/1", blockPrefix + " current command/1", "autorouting", "on");
    add_line(model, blockPrefix + " error gain/1", blockPrefix + " error integral/1", "autorouting", "on");
    add_line(model, blockPrefix + " error integral/1", blockPrefix + " Ki/1", "autorouting", "on");
    add_line(model, blockPrefix + " Ki/1", blockPrefix + " current command/2", "autorouting", "on");
    add_line(model, blockPrefix + " qdot/1", blockPrefix + " Kd/1", "autorouting", "on");
    add_line(model, blockPrefix + " Kd/1", blockPrefix + " current command/3", "autorouting", "on");
    add_line(model, blockPrefix + " current command/1", blockPrefix + " current command limit/1", "autorouting", "on");

    add_block("simulink/Math Operations/Sum", model + "/" + blockPrefix + " current error", ...
        "Inputs", "+-", ...
        "Position", [x0+580 y0+10 x0+615 y0+70]);
    add_block("simulink/Math Operations/Gain", model + "/" + blockPrefix + " current Kp", ...
        "Gain", "Kp_cur", ...
        "Position", [x0+650 y0-25 x0+720 y0+15]);
    add_block("simulink/Continuous/Integrator", model + "/" + blockPrefix + " current error integral", ...
        "InitialCondition", "0", ...
        "LimitOutput", "on", ...
        "UpperSaturationLimit", "v_int_limit", ...
        "LowerSaturationLimit", "-v_int_limit", ...
        "Position", [x0+650 y0+35 x0+695 y0+80]);
    add_block("simulink/Math Operations/Gain", model + "/" + blockPrefix + " current Ki", ...
        "Gain", "Ki_cur", ...
        "Position", [x0+730 y0+35 x0+800 y0+80]);
    add_block("simulink/Math Operations/Sum", model + "/" + blockPrefix + " voltage command", ...
        "Inputs", "++", ...
        "Position", [x0+835 y0+5 x0+870 y0+65]);
    add_block("simulink/Discontinuities/Saturation", model + "/" + blockPrefix + " voltage saturation", ...
        "UpperLimit", "Udc", ...
        "LowerLimit", "-Udc", ...
        "Position", [x0+905 y0+15 x0+985 y0+65]);
    add_block("simulink/Math Operations/Gain", model + "/" + blockPrefix + " coil R drop", ...
        "Gain", "Rcoil", ...
        "Position", [x0+935 y0+105 x0+1005 y0+145]);
    add_block("simulink/Math Operations/Sum", model + "/" + blockPrefix + " coil voltage balance", ...
        "Inputs", "+-", ...
        "Position", [x0+1020 y0+30 x0+1055 y0+90]);
    add_block("simulink/Math Operations/Gain", model + "/" + blockPrefix + " one over L", ...
        "Gain", "1/Lcoil", ...
        "Position", [x0+1090 y0+35 x0+1165 y0+85]);
    add_block("simulink/Continuous/Integrator", model + "/" + blockPrefix + " current actual", ...
        "InitialCondition", "0", ...
        "Position", [x0+1195 y0+35 x0+1240 y0+80]);

    add_line(model, blockPrefix + " current command limit/1", blockPrefix + " current error/1", "autorouting", "on");
    add_line(model, blockPrefix + " current actual/1", blockPrefix + " current error/2", "autorouting", "on");
    add_line(model, blockPrefix + " current error/1", blockPrefix + " current Kp/1", "autorouting", "on");
    add_line(model, blockPrefix + " current Kp/1", blockPrefix + " voltage command/1", "autorouting", "on");
    add_line(model, blockPrefix + " current error/1", blockPrefix + " current error integral/1", "autorouting", "on");
    add_line(model, blockPrefix + " current error integral/1", blockPrefix + " current Ki/1", "autorouting", "on");
    add_line(model, blockPrefix + " current Ki/1", blockPrefix + " voltage command/2", "autorouting", "on");
    add_line(model, blockPrefix + " voltage command/1", blockPrefix + " voltage saturation/1", "autorouting", "on");
    add_line(model, blockPrefix + " voltage saturation/1", blockPrefix + " coil voltage balance/1", "autorouting", "on");
    add_line(model, blockPrefix + " current actual/1", blockPrefix + " coil R drop/1", "autorouting", "on");
    add_line(model, blockPrefix + " coil R drop/1", blockPrefix + " coil voltage balance/2", "autorouting", "on");
    add_line(model, blockPrefix + " coil voltage balance/1", blockPrefix + " one over L/1", "autorouting", "on");
    add_line(model, blockPrefix + " one over L/1", blockPrefix + " current actual/1", "autorouting", "on");

    add_block("simulink/Signal Routing/Mux", model + "/" + blockPrefix + " force mux", ...
        "Inputs", "2", ...
        "Position", [x0+1285 y0+5 x0+1320 y0+75]);
    forceExpression = "Kr*((ir0+u(1))^2/((gr0-u(2))^2+gap_reg^2) - (ir0-u(1))^2/((gr0+u(2))^2+gap_reg^2))";
    add_block("simulink/User-Defined Functions/Fcn", model + "/" + blockPrefix + " AMB force", ...
        "Expr", forceExpression, ...
        "Position", [x0+1360 y0+15 x0+1500 y0+65]);
    add_line(model, blockPrefix + " current actual/1", blockPrefix + " force mux/1", "autorouting", "on");
    add_line(model, blockPrefix + " q/1", blockPrefix + " force mux/2", "autorouting", "on");
    add_line(model, blockPrefix + " force mux/1", blockPrefix + " AMB force/1", "autorouting", "on");
end

function addContactStation(model, station, xBlock, yBlock, xdotBlock, ydotBlock, x0, y0)
    add_block("simulink/Signal Routing/Mux", model + "/" + station + " contact mux", ...
        "Inputs", "4", ...
        "Position", [x0 y0 x0+35 y0+95]);
    add_block("simulink/User-Defined Functions/Interpreted MATLAB Function", model + "/" + station + " contact Fx", ...
        "MATLABFcn", "amb_contact_fx(u,K_contact,C_contact,backup_clearance)", ...
        "Position", [x0+75 y0+5 x0+300 y0+40]);
    add_block("simulink/User-Defined Functions/Interpreted MATLAB Function", model + "/" + station + " contact Fy", ...
        "MATLABFcn", "amb_contact_fy(u,K_contact,C_contact,backup_clearance)", ...
        "Position", [x0+75 y0+55 x0+300 y0+90]);
    add_line(model, xBlock + "/1", station + " contact mux/1", "autorouting", "on");
    add_line(model, yBlock + "/1", station + " contact mux/2", "autorouting", "on");
    add_line(model, xdotBlock + "/1", station + " contact mux/3", "autorouting", "on");
    add_line(model, ydotBlock + "/1", station + " contact mux/4", "autorouting", "on");
    add_line(model, station + " contact mux/1", station + " contact Fx/1", "autorouting", "on");
    add_line(model, station + " contact mux/1", station + " contact Fy/1", "autorouting", "on");
end

function addMomentBranch(model, sourceBlock, gainValue, gainName, x0, y0)
    add_block("simulink/Math Operations/Gain", model + "/" + gainName, ...
        "Gain", gainValue, ...
        "Position", [x0 y0 x0+70 y0+35]);
    add_line(model, sourceBlock + "/1", gainName + "/1", "autorouting", "on");
end

function addOutput(model, sourceBlock, varName, x0, y0)
    add_block("simulink/Sinks/To Workspace", model + "/" + varName + "_to_workspace", ...
        "VariableName", varName, ...
        "SaveFormat", "Timeseries", ...
        "Position", [x0 y0 x0+110 y0+30]);
    add_line(model, sourceBlock + "/1", varName + "_to_workspace/1", "autorouting", "on");
end

function addRadiusMonitor(model, station, xBlock, yBlock, varName, x0, y0)
    add_block("simulink/Signal Routing/Mux", model + "/" + station + " radius mux", ...
        "Inputs", "2", ...
        "Position", [x0 y0 x0+35 y0+60]);
    add_block("simulink/User-Defined Functions/Fcn", model + "/" + station + " radius", ...
        "Expr", "sqrt(u(1)^2+u(2)^2)", ...
        "Position", [x0+75 y0+5 x0+185 y0+55]);
    add_block("simulink/Sinks/To Workspace", model + "/" + varName + "_to_workspace", ...
        "VariableName", varName, ...
        "SaveFormat", "Timeseries", ...
        "Position", [x0+230 y0+10 x0+340 y0+40]);
    add_line(model, xBlock + "/1", station + " radius mux/1", "autorouting", "on");
    add_line(model, yBlock + "/1", station + " radius mux/2", "autorouting", "on");
    add_line(model, station + " radius mux/1", station + " radius/1", "autorouting", "on");
    add_line(model, station + " radius/1", varName + "_to_workspace/1", "autorouting", "on");
end

function sig = getSignal(simOut, name)
    try
        sig = simOut.get(name);
    catch
        sig = evalin("base", name);
    end
end

function metrics = calculateMetrics(simOut, acceptanceRadius, finalRadiusLimit, finalAngleLimit, irMax)
    rA = getSignal(simOut, "r_A");
    rB = getSignal(simOut, "r_B");
    thx = getSignal(simOut, "theta_x");
    thy = getSignal(simOut, "theta_y");
    currents = [
        squeeze(getSignal(simOut, "i_Ax").Data)
        squeeze(getSignal(simOut, "i_Ay").Data)
        squeeze(getSignal(simOut, "i_Bx").Data)
        squeeze(getSignal(simOut, "i_By").Data)
        ];
    forces = [
        squeeze(getSignal(simOut, "F_Ax").Data)
        squeeze(getSignal(simOut, "F_Ay").Data)
        squeeze(getSignal(simOut, "F_Bx").Data)
        squeeze(getSignal(simOut, "F_By").Data)
        ];

    rAData = squeeze(rA.Data);
    rBData = squeeze(rB.Data);
    thxData = squeeze(thx.Data);
    thyData = squeeze(thy.Data);

    metrics.maxRA_mm = max(rAData) * 1e3;
    metrics.maxRB_mm = max(rBData) * 1e3;
    metrics.finalRA_mm = rAData(end) * 1e3;
    metrics.finalRB_mm = rBData(end) * 1e3;
    metrics.finalThetaX_mrad = thxData(end) * 1e3;
    metrics.finalThetaY_mrad = thyData(end) * 1e3;
    metrics.peakCurrent_A = max(abs(currents), [], "all");
    metrics.peakForce_N = max(abs(forces), [], "all");
    metrics.currentSatRatio = mean(abs(currents) >= 0.999 * irMax, "all");
    metrics.pass = metrics.maxRA_mm < acceptanceRadius*1e3 ...
        && metrics.maxRB_mm < acceptanceRadius*1e3 ...
        && metrics.finalRA_mm < finalRadiusLimit*1e3 ...
        && metrics.finalRB_mm < finalRadiusLimit*1e3 ...
        && abs(metrics.finalThetaX_mrad) < finalAngleLimit*1e3 ...
        && abs(metrics.finalThetaY_mrad) < finalAngleLimit*1e3 ...
        && metrics.currentSatRatio < 0.05;
end

function voltageMetrics = calculateVoltageMetrics(simOut, UdcValue)
    voltages = [
        squeeze(getSignal(simOut, "v_Ax").Data)
        squeeze(getSignal(simOut, "v_Ay").Data)
        squeeze(getSignal(simOut, "v_Bx").Data)
        squeeze(getSignal(simOut, "v_By").Data)
        ];
    voltageMetrics.peakVoltage_V = max(abs(voltages));
    voltageMetrics.voltageSatRatio = mean(abs(voltages) >= 0.999 * UdcValue, "all");
end

function contactMetrics = calculateContactMetrics(simOut, backupClearance)
    rA = squeeze(getSignal(simOut, "r_A").Data);
    rB = squeeze(getSignal(simOut, "r_B").Data);
    contactForces = [
        squeeze(getSignal(simOut, "F_contact_Ax").Data)
        squeeze(getSignal(simOut, "F_contact_Ay").Data)
        squeeze(getSignal(simOut, "F_contact_Bx").Data)
        squeeze(getSignal(simOut, "F_contact_By").Data)
        ];
    penetration = max([rA-backupClearance; rB-backupClearance], 0);
    contactMetrics.contactDetected = any(penetration > 1e-9);
    contactMetrics.maxPenetration_mm = max(penetration) * 1e3;
    contactMetrics.peakContactForce_N = max(abs(contactForces));
end

function dispRowToFile(fid, row)
    names = row.Properties.VariableNames;
    for k = 1:numel(names)
        value = row.(names{k});
        if iscell(value)
            value = value{1};
        end
        if isstring(value)
            fprintf(fid, "  %s: %s\n", names{k}, value);
        elseif islogical(value)
            fprintf(fid, "  %s: %d\n", names{k}, value);
        else
            fprintf(fid, "  %s: %.12g\n", names{k}, value);
        end
    end
end

function plotSweepSummary(sweepResults, resultsDir)
    figure("Name", "AMB radial 4DOF R-L coil voltage-limit parameter sweep", "Color", "w");
    tiledlayout(2, 2, "TileSpacing", "compact", "Padding", "compact");

    nexttile;
    scatter(sweepResults.rpm, sweepResults.max_station_radius_mm, 38, sweepResults.unbalance_gmm, "filled");
    grid on; colorbar;
    xlabel("Speed / rpm"); ylabel("Max station radius / mm");
    title("Radius versus speed");

    nexttile;
    scatter(sweepResults.Lcoil_mH, sweepResults.peak_voltage_V, 38, sweepResults.Udc_V, "filled");
    grid on; colorbar;
    xlabel("Coil inductance / mH"); ylabel("Peak voltage / V");
    title("Voltage versus inductance");

    nexttile;
    grouped = groupsummary(sweepResults, "Udc_V", "max", "voltage_sat_ratio");
    bar(grouped.Udc_V, grouped.max_voltage_sat_ratio);
    grid on;
    xlabel("Udc / V"); ylabel("Max voltage saturation ratio");
    title("Voltage saturation check");

    nexttile;
    passCounts = groupsummary(sweepResults, "pass");
    bar(categorical(string(passCounts.pass)), passCounts.GroupCount);
    grid on;
    xlabel("Pass flag"); ylabel("Case count");
    title("Pass/fail distribution");

    figPath = fullfile(resultsDir, "AMB_Radial_4DOF_RLCoil_VLimit_ParamSweep_Summary.png");
    svgPath = fullfile(resultsDir, "AMB_Radial_4DOF_RLCoil_VLimit_ParamSweep_Summary.svg");
    print(gcf, figPath, "-dpng", "-r180");
    print(gcf, svgPath, "-dsvg");
    fprintf("Sweep figure PNG: %s\n", figPath);
    fprintf("Sweep figure SVG: %s\n", svgPath);
end

function plotValidationResults(simOutputs, cases, resultsDir, acceptanceRadius)
    figure("Name", "AMB radial 4DOF backup-bearing contact validation", "Color", "w");
    tiledlayout(2, 2, "TileSpacing", "compact", "Padding", "compact");
    for k = 1:numel(simOutputs)
        simOut = simOutputs{k};
        x = getSignal(simOut, "x_cg");
        y = getSignal(simOut, "y_cg");
        thx = getSignal(simOut, "theta_x");
        thy = getSignal(simOut, "theta_y");
        rA = getSignal(simOut, "r_A");
        rB = getSignal(simOut, "r_B");
        t = x.Time;
        nexttile;
        yyaxis left;
        plot(t, squeeze(x.Data)*1e3, "LineWidth", 1.1); hold on;
        plot(t, squeeze(y.Data)*1e3, "LineWidth", 1.1);
        plot(t, squeeze(rA.Data)*1e3, "--", "LineWidth", 1.0);
        plot(t, squeeze(rB.Data)*1e3, "--", "LineWidth", 1.0);
        yline(acceptanceRadius*1e3, ":r", "limit");
        ylabel("Displacement / mm");
        yyaxis right;
        plot(t, squeeze(thx.Data)*1e3, "LineWidth", 1.0);
        plot(t, squeeze(thy.Data)*1e3, "LineWidth", 1.0);
        ylabel("Tilt / mrad");
        grid on;
        xlabel("Time / s");
        title(strrep(cases(k).name, "_", " "));
        legend("x", "y", "r_A", "r_B", "theta_x", "theta_y", "Location", "best");
    end
    figPath = fullfile(resultsDir, "AMB_Radial_4DOF_BackupBearingContact_Validation.png");
    svgPath = fullfile(resultsDir, "AMB_Radial_4DOF_BackupBearingContact_Validation.svg");
    print(gcf, figPath, "-dpng", "-r180");
    print(gcf, svgPath, "-dsvg");
    fprintf("Validation figure PNG: %s\n", figPath);
    fprintf("Validation figure SVG: %s\n", svgPath);
end
