function [x_k] = func_position(x_0, u)
% From the project team's formation scripts. See PROVENANCE.md.

dist     = u(1, :);
phi      = u(2, :);
x_k      = zeros(3, length(dist)+1);
x_k(:,1) = x_0;

for i=2:(length(dist)+1)
    if(phi(i-1) == 0)
        x_k(1,i) = x_k(1,i-1) + dist(i-1)*cos(x_k(3,i-1));
        x_k(2,i) = x_k(2,i-1) + dist(i-1)*sin(x_k(3,i-1));
    else
        VoW = dist(i-1)/phi(i-1);
        x_k(1,i) = x_k(1,i-1) - VoW*(sin(x_k(3,i-1)) - sin(x_k(3,i-1)+phi(i-1)));
        x_k(2,i) = x_k(2,i-1) + VoW*(cos(x_k(3,i-1)) - cos(x_k(3,i-1)+phi(i-1)));
    end
    x_k(3,i) = x_k(3,i-1) + phi(i-1);
end
end
