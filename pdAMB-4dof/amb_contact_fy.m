function Fy = amb_contact_fy(u, K_contact, C_contact, backup_clearance)
% Radial backup-bearing contact force in Y direction.
x = u(1);
y = u(2);
xdot = u(3);
ydot = u(4);
r = sqrt(x*x + y*y + 1e-24);
if r > backup_clearance
    penetration = r - backup_clearance;
    vr = (x*xdot + y*ydot) / r;
    Fn = K_contact*penetration + C_contact*vr;
    Fy = -Fn*y/r;
else
    Fy = 0;
end
end
