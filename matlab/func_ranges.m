function[Vx_ctrl,Vy_ctrl] = func_ranges(Vx,Vy,maxV,WC)
% From the project team's formation scripts. See PROVENANCE.md.

Vrx   = Vx + Vy*WC;
Vry   = Vx - Vy*WC;
ratio = max(abs(Vrx), abs(Vry))/maxV;
if(ratio > 1)
    Vrx = Vrx/ratio;
    Vry = Vry/ratio;
end

Vx_ctrl = 1/2 *( Vrx + Vry );
Vy_ctrl = 1/(2*WC) *( Vrx - Vry );

if(abs(Vy_ctrl)<1e-6)
   Vy_ctrl=0;
end
end
