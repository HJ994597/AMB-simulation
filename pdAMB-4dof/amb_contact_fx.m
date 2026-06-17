function Fx = amb_contact_fx(u, K_contact, C_contact, backup_clearance)
% Radial backup-bearing contact force in X direction.
x = u(1);
y = u(2);
xdot = u(3);
ydot = u(4);
r = sqrt(x*x + y*y + 1e-24);
if r > backup_clearance
    penetration = r - backup_clearance;
    vr = (x*xdot + y*ydot) / r;
    Fn = K_contact*penetration + C_contact*vr;
    Fx = -Fn*x/r;
else
    Fx = 0;
end
end
