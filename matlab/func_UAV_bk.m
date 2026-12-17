function [V, W] = func_UAV_bk(Vx, Vy, theta, e)
% From the project team's formation scripts. See PROVENANCE.md.

if e == 0
   e = eps;
end
out = [1 0; 0 1/e] * [cos(theta)  sin(theta); -sin(theta) cos(theta)]*[Vx; Vy];
V   = out(1);
W   = out(2);
end
