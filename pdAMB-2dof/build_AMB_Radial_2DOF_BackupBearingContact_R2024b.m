% build_AMB_Radial_2DOF_BackupBearingContact_R2024b.m
% Step 5 radial AMB model: add a preliminary radial backup-bearing
% spring-damper contact model to the Step 4 electrical-dynamics model.

clear; clc;

baseModel = "AMB_Radial_2DOF_FixedSpeedUnbalance_RLCoil_VLimit_R2024b";
model = "AMB_Radial_2DOF_BackupBearingContact_R2024b";
slxFile = model + ".slx";

if ~isfile(baseModel + ".slx")
    run("build_AMB_Radial_2DOF_FixedSpeedUnbalance_RLCoil_VLimit_R2024b.m");
end

% Re-establish all model parameters after the standalone builder's clear.
m=1200; gr0=0.8e-3; ir0=10; ir_max=9; Fr_peak=6e3;
Kr=Fr_peak*gr0^2/(ir0+ir_max)^2; gap_reg=0.15*gr0;
Kp_r=2.5e4; Ki_r=1e5; Kd_r=250; i_int_max=1; e_int_limit=i_int_max/Ki_r;
x_ref=0; y_ref=0; x_init=0; y_init=0; xdot_init=0; ydot_init=0;
warning_radius=0.30e-3; backup_clearance=0.45e-3; acceptance_radius=0.95*backup_clearance;
speed_rpm=13000; omega=speed_rpm*2*pi/60; rotation_frequency=speed_rpm/60;
unbalance_gmm=882; unbalance_kgm=unbalance_gmm*1e-6;
unbalance_force_amplitude=unbalance_kgm*omega^2; phase0=0;
R_coil=1; L_coil=20e-3; Udc=120; i_actual0=0; Kp_cur=80; Ki_cur=3000;
u_int_max=Udc; ierr_int_limit=u_int_max/Ki_cur;

% Preliminary contact assumptions. Replace with identified backup-bearing
% stiffness and damping before detailed design decisions.
K_contact=5.0e8;           % N/m
contact_damping_ratio=0.20;
C_contact=2*contact_damping_ratio*sqrt(m*K_contact); % N*s/m
contact_radius_epsilon=1e-9;
contact_smooth_displacement=1e-10;
contact_smooth_velocity=1e-8;
t_stop=0.5;

parameterNames = ["m","gr0","ir0","ir_max","Fr_peak","Kr","gap_reg", ...
    "Kp_r","Ki_r","Kd_r","i_int_max","e_int_limit","x_ref","y_ref", ...
    "x_init","y_init","xdot_init","ydot_init","warning_radius", ...
    "backup_clearance","acceptance_radius","speed_rpm","omega", ...
    "rotation_frequency","unbalance_gmm","unbalance_kgm", ...
    "unbalance_force_amplitude","phase0","R_coil","L_coil","Udc", ...
    "i_actual0","Kp_cur","Ki_cur","u_int_max","ierr_int_limit", ...
    "K_contact","contact_damping_ratio","C_contact","contact_radius_epsilon"];
parameterNames=[parameterNames,"contact_smooth_displacement","contact_smooth_velocity"];
for parameterName=parameterNames, assignin("base",parameterName,eval(parameterName)); end

if bdIsLoaded(baseModel), close_system(baseModel,0); end
if bdIsLoaded(model), close_system(model,0); end
if isfile(slxFile), delete(slxFile); end
load_system(baseModel); save_system(baseModel,slxFile); close_system(baseModel,0); load_system(model);

set_param(model,"StopTime",num2str(t_stop),"Solver","ode15s", ...
    "RelTol","1e-5","AbsTol","1e-8","MaxStep","1e-5", ...
    "SaveOutput","on","ReturnWorkspaceOutputs","on");

%% Contact-force calculation from x, y, xdot, ydot
add_block("simulink/Signal Routing/Mux",model+"/Contact state mux", ...
    "Inputs","4","Position",[1220 790 1255 875]);

rExpr="sqrt(u(1)^2+u(2)^2)";
safeRadiusExpr="sqrt(u(1)^2+u(2)^2+contact_radius_epsilon^2)";
rdotExpr="(u(1)*u(3)+u(2)*u(4))/"+safeRadiusExpr;
deltaExpr="("+rExpr+"-backup_clearance)";
penetrationExpr="0.5*("+deltaExpr+"+sqrt("+deltaExpr+"^2+contact_smooth_displacement^2))";
positiveRdotExpr="0.5*("+rdotExpr+"+sqrt(("+rdotExpr+")^2+contact_smooth_velocity^2))";
contactBlendExpr=penetrationExpr+"/("+penetrationExpr+"+contact_radius_epsilon)";
normalExpr="K_contact*"+penetrationExpr+"+C_contact*"+positiveRdotExpr+"*"+contactBlendExpr;
fxExpr="-u(1)/"+safeRadiusExpr+"*("+normalExpr+")";
fyExpr="-u(2)/"+safeRadiusExpr+"*("+normalExpr+")";

add_block("simulink/User-Defined Functions/Fcn",model+"/Backup bearing Fx", ...
    "Expr",fxExpr,"Position",[1305 785 1490 825]);
add_block("simulink/User-Defined Functions/Fcn",model+"/Backup bearing Fy", ...
    "Expr",fyExpr,"Position",[1305 845 1490 885]);

add_block("simulink/Sinks/To Workspace",model+"/Fx_contact_to_workspace", ...
    "VariableName","Fx_contact","SaveFormat","Timeseries","Position",[1535 785 1660 815]);
add_block("simulink/Sinks/To Workspace",model+"/Fy_contact_to_workspace", ...
    "VariableName","Fy_contact","SaveFormat","Timeseries","Position",[1535 845 1660 875]);

add_line(model,"X position/1","Contact state mux/1","autorouting","on");
add_line(model,"Y position/1","Contact state mux/2","autorouting","on");
add_line(model,"X velocity/1","Contact state mux/3","autorouting","on");
add_line(model,"Y velocity/1","Contact state mux/4","autorouting","on");
add_line(model,"Contact state mux/1","Backup bearing Fx/1","autorouting","on");
add_line(model,"Contact state mux/1","Backup bearing Fy/1","autorouting","on");
add_line(model,"Backup bearing Fx/1","Fx_contact_to_workspace/1","autorouting","on");
add_line(model,"Backup bearing Fy/1","Fy_contact_to_workspace/1","autorouting","on");

set_param(model+"/X net radial force","Inputs","+++");
set_param(model+"/Y net radial force","Inputs","+++");
add_line(model,"Backup bearing Fx/1","X net radial force/3","autorouting","on");
add_line(model,"Backup bearing Fy/1","Y net radial force/3","autorouting","on");

annotationText=strjoin([
    "Radial 2-DOF AMB - Step 5: preliminary backup-bearing contact"
    "Contact activates when radius >= backup clearance"
    "Normal force = K_contact*penetration + C_contact*max(radial_velocity,0)"
    "Contact force acts radially toward the geometric center"
    "Backup clearance = "+string(backup_clearance*1e3)+" mm"
    "Preliminary K_contact = "+string(K_contact)+" N/m; C_contact = "+string(C_contact)+" N*s/m"
    "Contact parameters require replacement using actual backup-bearing structural data"
    ],newline);
annotationHandles=find_system(model,"FindAll","on","Type","annotation");
if ~isempty(annotationHandles), set_param(annotationHandles(1),"Text",annotationText); end
save_system(model,slxFile);

%% Case A: normal operation, contact must remain inactive
normalIn=Simulink.SimulationInput(model);
normalIn=normalIn.setModelParameter("StopTime",num2str(t_stop));
normalOut=sim(normalIn);
normalMetrics=contactMetrics(normalOut,backup_clearance);

%% Case B: initial radial position beyond backup clearance
contactIn=Simulink.SimulationInput(model);
contactIn=contactIn.setModelParameter("StopTime","0.15");
contactIn=contactIn.setVariable("x_init",0.50e-3);
contactIn=contactIn.setVariable("y_init",0);
contactIn=contactIn.setVariable("unbalance_force_amplitude",0);
contactOut=sim(contactIn);
contactMetricsResult=contactMetrics(contactOut,backup_clearance);

normalPass=normalMetrics.contactRatio==0;
contactDirectionPass=contactMetricsResult.initialFxContact<0;
exitContactPass=contactMetricsResult.finalRadiusMm<backup_clearance*1e3;
penetrationPass=contactMetricsResult.maxPenetrationMm<0.10;
step5Pass=normalPass&&contactDirectionPass&&exitContactPass&&penetrationPass;

fprintf("Created %s\n",slxFile);
fprintf("\nStep 5 backup-bearing contact results\n");
fprintf("Normal case: max radius = %.6g mm, contact ratio = %.6g %%, pass = %d\n", ...
    normalMetrics.maxRadiusMm,normalMetrics.contactRatio*100,normalPass);
fprintf("Contact case: initial contact Fx = %.6g N, direction pass = %d\n", ...
    contactMetricsResult.initialFxContact,contactDirectionPass);
fprintf("Contact case: maximum penetration = %.6g mm, peak contact force = %.6g N\n", ...
    contactMetricsResult.maxPenetrationMm,contactMetricsResult.peakContactForceN);
fprintf("Contact case: contact duration = %.6g s, final radius = %.6g mm, exit pass = %d\n", ...
    contactMetricsResult.contactDurationS,contactMetricsResult.finalRadiusMm,exitContactPass);
fprintf("Overall Step 5 pass = %d\n",step5Pass);

figure("Name","Radial AMB Step 5 backup-bearing contact","Color","w");
s=readContactSignals(contactOut);
subplot(2,2,1); plot(s.t,s.r*1e3,"LineWidth",1.1); hold on;
yline(backup_clearance*1e3,"--r","backup clearance"); grid on;
xlabel("Time / s"); ylabel("Radius / mm"); title("Contact recovery radius");
subplot(2,2,2); plot(s.x*1e3,s.y*1e3,"LineWidth",1.1); axis equal; grid on;
xlabel("x / mm"); ylabel("y / mm"); title("Rotor-center trajectory");
subplot(2,2,3); plot(s.t,s.Fcx/1e3,s.t,s.Fcy/1e3,"LineWidth",1.1); grid on;
xlabel("Time / s"); ylabel("Contact force / kN"); title("Backup-bearing contact force"); legend("Fx","Fy");
subplot(2,2,4); plot(s.t,s.ixActual,s.t,s.iyActual,"LineWidth",1.1); grid on;
xlabel("Time / s"); ylabel("Current / A"); title("Actual control current"); legend("ix","iy");

function metrics=contactMetrics(simOut,clearance)
    s=readContactSignals(simOut);
    forceMagnitude=sqrt(s.Fcx.^2+s.Fcy.^2);
    penetration=max(0,s.r-clearance);
    active=penetration>1e-9;
    metrics.maxRadiusMm=max(s.r)*1e3;
    metrics.finalRadiusMm=s.r(end)*1e3;
    metrics.maxPenetrationMm=max(penetration)*1e3;
    metrics.peakContactForceN=max(forceMagnitude);
    metrics.contactRatio=mean(active);
    if any(active), metrics.contactDurationS=s.t(find(active,1,"last"))-s.t(find(active,1,"first"));
    else, metrics.contactDurationS=0; end
    metrics.initialFxContact=s.Fcx(1);
end

function s=readContactSignals(simOut)
    x=getSignal(simOut,"x_radial"); y=getSignal(simOut,"y_radial");
    r=getSignal(simOut,"radius_radial"); fx=getSignal(simOut,"Fx_contact"); fy=getSignal(simOut,"Fy_contact");
    ix=getSignal(simOut,"ix_actual"); iy=getSignal(simOut,"iy_actual");
    s.t=x.Time(:); s.x=squeeze(x.Data); s.y=squeeze(y.Data); s.r=squeeze(r.Data);
    s.Fcx=squeeze(fx.Data); s.Fcy=squeeze(fy.Data);
    s.ixActual=squeeze(ix.Data); s.iyActual=squeeze(iy.Data);
end

function sig=getSignal(simOut,name)
    try, sig=simOut.get(name); catch, sig=evalin("base",name); end
end
