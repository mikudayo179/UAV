function result = scene3d()
% Adapted from the project team's main3D.m. See PROVENANCE.md.

Asys = [0,1,0,0;
0,0,0,0;
0,0,0,1;
0,0,0,0];
Bsys = [0,0;
1,0;
0,0;
0,1];
Csys = [1,1,1,1];
% Scenario parameters. Kg is fixed for the entire run.
UAV_num = 100;
Width = 100;
TIMES = 22;
Radius = 3;
Speedv = 5;
Goal = [Width,Width/2,0.8*Width];
Speed_0 = zeros(UAV_num,3);
Speed_0(1,:) = [1 0 0];
Kg = 0.4;
Position_0 = zeros(UAV_num,4);

C1 = [2*Width/3,Width/2-10,Width/2];
R1 = 6;
C2 = [2*Width/3,Width/2+10,Width/2];
R2 = 6;
C = [C1;C2];
R = [R1;R2];

% Sample the initial distribution and reject pairs within 0.5 m.
for i = 1:UAV_num
    if norm(Speed_0(i,:))~=0
        Speed_0(i,:) = Speed_0(i,:)/norm(Speed_0(i,:));
    end
    while 1
        Position_0(i,:) = [rand*Width/4,randn*Width/40+Width/2, randn*Width/40+Width/2,atan2(Speed_0(i,2), Speed_0(i,1))];
        d = func_dist_btuav(Position_0(1:i-1,1:3), Position_0(i,1:3));
        if( all(d>0.5))
            break
        end
    end
end
Position = Position_0;
Speed = Speed_0;

% Column 1 precedes the first update.
ts = 0.05;
e = 0.6;
i = 1;
p_vecx = zeros(size(Position,1), ceil(TIMES/ts));
p_vecy = zeros(size(Position,1), ceil(TIMES/ts));
p_vecz = zeros(size(Position,1), ceil(TIMES/ts));
p_vecx(:,i) = Position(:,1);
p_vecy(:,i) = Position(:,2);
p_vecz(:,i) = Position(:,3);

nSamples = numel(0:ts:TIMES) + 1;
state = zeros(UAV_num, nSamples, 3);
state(:,1,:) = reshape(Position(:,1:3), UAV_num,1,3);
% The original display arrays start at column 2. MATLAB fills column 1 with zeros.
% Do not silently substitute the initial positions in that display history.
for t = 0:ts:TIMES

    i = i+1;
    % Run one controller per plane, then average the paired axis estimates.
    Speed1 = func_Collaborative_control(Asys,Bsys,Csys,Position(:,[1,2,4]),Speed(:,[1,2]),Radius,10);
    Speed2 = func_Collaborative_control(Asys,Bsys,Csys,Position(:,[2,3,4]),Speed(:,[2,3]),Radius,10);
    Speed3 = func_Collaborative_control(Asys,Bsys,Csys,Position(:,[1,3,4]),Speed(:,[1,3]),Radius,10);
    Speed = [Speed1(:,1)+Speed3(:,1),Speed1(:,2)+Speed2(:,1),Speed2(:,2)+Speed3(:,2)]/2;
    % Stochastic link weights feed the observation correction.
    rij = binornd(100000,0.001,UAV_num,1).*binornd(100000,0.001,UAV_num,1)'/100000/100000;
    aij = 0.5+randn(UAV_num,UAV_num)/25;
    r_ij = aij*rij;
    ru_ij = aij*(1-rij);
    for i1 = 1:UAV_num
        for j1 = 1:UAV_num
            if i1==j1
                Lr(i1,j1) = sum(ru_ij(i1,:));
            else
                Lr(i1,j1) = -1*(ru_ij(i1,j1));
            end
        end
    end
    Lr = Lr/max(max(abs(Lr)));
    for i1 = 1:UAV_num
        for j1 = 1:UAV_num
            if i1==j1
                Lr_(i1,j1) = sum(r_ij(i1,:));
            else
                Lr_(i1,j1) = -1*(r_ij(i1,j1));
            end
        end
    end
    Lr_ = Lr_/max(max(abs(Lr_)));
    IN = eye(UAV_num,UAV_num);
    Cof1 = conv2(Lr,IN,'same');
    Cof2 = conv2(Lr_,IN,'same');
    Cof1 = Cof1/max(max(abs(Cof1)));
    Cof2 = Cof2/max(max(abs(Cof2)));
    if t>0
        Xxu_ = Cof1*[p_vecx2(:,i-1),p_vecy2(:,i-1),p_vecz2(:,i-1)];
        Xx_ = Cof2*[p_vecx2(:,i-1),p_vecy2(:,i-1),p_vecz2(:,i-1)];
    else
        Xxu_ = zeros(UAV_num,3);
        Xx_ = zeros(UAV_num,3);
    end
    % Only Xt1 is added to the log. Xxu_ and Xx_ are legacy intermediates.
    if i>2
        Xt1 = conv2(IN,Asys,'same')/UAV_num/UAV_num*[p_vecx2(:,i-1),p_vecy2(:,i-1),p_vecz2(:,i-1)] + ...
            conv2(Lr,Bsys,'same')/UAV_num/UAV_num*[p_vecx2(:,i-1),p_vecy2(:,i-1),p_vecz2(:,i-1)] + ...
            conv2(Lr,Bsys,'same')/UAV_num/UAV_num*[p_vecx2(:,i-2),p_vecy2(:,i-2),p_vecz2(:,i-2)];
    else
        Xt1 = zeros(UAV_num,3);
    end
    % Select straight travel, a tangent-like detour or goal guidance.
    for j = 1:UAV_num
        theta = atan((Goal(2)-Position(j,2))/(Goal(1)-Position(j,1)));
        theta_ = atan((Goal(3)-Position(j,3))/(Goal(2)-Position(j,2)));
        for jc = 1:2
            dist(jc) = sqrt((Position(j,1) - C(jc,1))^2 + (Position(j,2) - C(jc,2))^2 + (Position(j,3) - C(jc,3))^2);
        end
        [V,I] = min(dist);
        % The corridor test uses y. The trigger uses the nearest centre distance.
        if Position(j,1)<=max(C(1,1),C(2,1))
            if Position(j,2)>1.02*(C(1,2)+R(1))  &  Position(j,2)<0.98*(C(2,2)-R(2))
                vv(j,:) = [0.8*Speedv,0,Speedv*sin(theta)*sin(theta_)];
            else
                if Position(j,2)<=1.02*(C(1,2)+R(1))
                    if dist(I) >= (1+6*Kg)*R(I)
                        vv(j,:) = [0.8*Speedv,0,Speedv*sin(theta)*sin(theta_)];
                    else
                        % The signed angle uses an expanded radius in the horizontal plane.
                        theta0 = atan((C(1,2)-Position(j,2))/(C(1,1)-Position(j,1)));
                        d0 = sqrt((C(1,2)-Position(j,2))^2+(C(1,1)-Position(j,1))^2);
                        theta1 = -real(asin(1.3*R(1)/d0));
                        if Position(j,2)<C(1,2)
                            thetas = theta1;
                        else
                            thetas = theta0+theta1;
                        end
                        vv(j,:) = 1.5*[Speedv*cos(thetas),Speedv*sin(thetas),Speedv*sin(theta)*sin(theta_)];
                    end
                end
                if Position(j,2)>=0.98*(C(2,2)-R(2))
                    if dist(I) >= (1+6*Kg)*R(I)
                        vv(j,:) = [0.8*Speedv,0,Speedv*sin(theta)*sin(theta_)];
                    else
                        theta0 = atan((C(2,2)-Position(j,2))/(C(2,1)-Position(j,1)));
                        d0 = sqrt((C(2,2)-Position(j,2))^2+(C(2,1)-Position(j,1))^2);
                        theta1 = real(asin(1.3*R(2)/d0));
                        if Position(j,2)<C(2,2)
                            thetas = theta0+theta1;
                        else
                            thetas = theta1;
                        end
                        vv(j,:) = 1.5*[Speedv*cos(thetas),Speedv*sin(thetas),Speedv*sin(theta)*sin(theta_)];
                    end
                end
            end
        else
            vv(j,:) = [Speedv*cos(theta),Speedv*sin(theta)*cos(theta_),Speedv*sin(theta)*sin(theta_)];
        end
    end
    % Gate the extra displacement by centroid distance.
    dist2 = sqrt((mean(Position(:,1)) - Goal(1))^2 + (mean(Position(:,2)) - Goal(2))^2 + (mean(Position(:,3)) - Goal(3))^2);
    if dist2<=sqrt(Radius*UAV_num)
        flag = 0;
        Position(:,1:3) = Position(:,1:3) + flag*(Speed+vv)*ts;
    else
        flag = 1;
        Position(:,1:3) = Position(:,1:3) + flag*(vv)*ts;
    end
    % A bounded planar motion step still runs when the gate closes.
    for j = 1:UAV_num
        [Vx1,Vy1] = func_UAV_bk(Speed(j,1),Speed(j,2),Position(j,4),e);
        [Vx2,Vz1] = func_UAV_bk(Speed(j,1),Speed(j,3),Position(j,4),e);
        [Vy2,Vz2] = func_UAV_bk(Speed(j,2),Speed(j,3),Position(j,4),e);
        [Vx1,Vy1] = func_ranges(Vx1,Vy1,1,0.2);
        [Vx2,Vz1] = func_ranges(Vx2,Vz1,1,0.2);
        [Vy2,Vz2] = func_ranges(Vy2,Vz2,1,0.2);
        x_k1 = func_position(Position(j,[1,2,4]), [Vx1;Vy1]*ts);
        x_k2 = func_position(Position(j,[1,3,4]), [Vx2;Vz1]*ts);
        x_k3 = func_position(Position(j,[2,3,4]), [Vy2;Vz2]*ts);
        tmps1 = [x_k1(:,end)]';
        tmps2 = [x_k2(:,end)]';
        tmps3 = [x_k3(:,end)]';
        Position(j,:) = [(tmps1(1)+tmps2(1))/2; ...
            (tmps1(2)+tmps3(1))/2; ...
            (tmps2(2)+tmps3(2))/2; ...
            (tmps1(3)+tmps2(3)+tmps3(3))/3];
    end

    % Save internal coordinates before applying the log correction.
    state(:,i,:) = reshape(Position(:,1:3), UAV_num,1,3);
    p_vecx(:,i) = Position(:,1)+Xt1(:,1);
    p_vecy(:,i) = Position(:,2)+Xt1(:,2);
    p_vecz(:,i) = Position(:,3)+Xt1(:,3);
    % Keep the observation unchanged until the first full window.
    if i<=32
        p_vecx2(:,i) = p_vecx(:,i);
        p_vecy2(:,i) = p_vecy(:,i);
        p_vecz2(:,i) = p_vecz(:,i);
    else
        p_vecx2(:,i) = mean(p_vecx(:,i-32:i),2);
        p_vecy2(:,i) = mean(p_vecy(:,i-32:i),2);
        p_vecz2(:,i) = mean(p_vecz(:,i-32:i),2);
    end

end

result = struct( ...
'state',state,'Goal',Goal,'C',C,'R',R,'ts',ts,'TIMES',TIMES,'UAV_num',UAV_num, ...
'Position',Position,'Position_0',Position_0,'Kg',Kg,'Radius',Radius,'Speedv',Speedv,'Width',Width, ...
'p_vecx',p_vecx,'p_vecx2',p_vecx2,'p_vecy',p_vecy,'p_vecy2',p_vecy2,'p_vecz',p_vecz,'p_vecz2',p_vecz2);
end
