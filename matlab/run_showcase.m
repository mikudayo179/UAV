function [plan,space] = run_showcase(showPlot)
% Run both scenes, then test the six minima and the centroid errors.
% Call run_showcase(false) for a console-only regression test.
if nargin==0, showPlot=true; end
[plan,space] = run_pair();
check_metrics(plan,space);
if showPlot
    figure('Name','Formation logs');
    tiledlayout(1,2);
    nexttile; hold on;
    plot(plan.p_vecx(1:5:end,:)',plan.p_vecy(1:5:end,:)');
    a=linspace(0,2*pi,180);
    for i=1:2
        plot(plan.C(i,1)+plan.R(i)*cos(a),plan.C(i,2)+plan.R(i)*sin(a),'k');
    end
    plot(plan.Goal(1),plan.Goal(2),'k+'); axis equal; grid on;
    xlabel('x (m)'); ylabel('y (m)'); title('Planar log, 20 tracks');
    nexttile; hold on;
    plot3(space.p_vecx(1:5:end,:)',space.p_vecy(1:5:end,:)',space.p_vecz(1:5:end,:)');
    [x,y,z]=sphere(20);
    for i=1:2
        c=space.C(i,:); r=space.R(i);
        surf(c(1)+x*r,c(2)+y*r,c(3)+z*r,'FaceAlpha',0.2,'EdgeAlpha',0.1);
    end
    plot3(space.Goal(1),space.Goal(2),space.Goal(3),'k+');
    axis equal; grid on; view(3);
    xlabel('x (m)'); ylabel('y (m)'); zlabel('z (m)'); title('Spatial log, 20 tracks');
end
end