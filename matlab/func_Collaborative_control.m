function Speedv = func_Collaborative_control(A,B,C,p, v,Radius,k1)
% From the project team's formation scripts. See PROVENANCE.md.
closed = Radius;

k2     = 1;
k3     = 1;
Speed  = 1;
N      = size(p,1);
Speedv = zeros(N, 2);

for i = 1:N
    d  = func_dist_btuav(p(:,1:2), p(i,1:2));
    jj = [1:i-1 i+1:N];
    R1 = zeros(1,2);
    R2 = zeros(1,2);
    R3 = zeros(1,2);
    for j=jj
        r = p(j,1:2) - p(i,1:2);
        if d(j) < closed
           R1 = R1 - k1*r/d(j);
        else
           R2 = R2 + k2*v(j,1:2);
           R3 = R3 + k3*p(j,1:2);
        end
    end
    % The denominator is all N-1 peers, including those that repelled this agent.
    R2          = R2/length(jj) - v(i,:);
    R3          = R3/length(jj) - p(i,1:2);

    X           = A*[R1;R2;R3;0,0] + B*randn(1,1)/100;
    Y           = C*X;

    Speedv(i,:) = Y + R1 + R2 + R3;
    Speedv(i,:) = Speed * Speedv(i,:)/norm(Speedv(i,:));
end
end
