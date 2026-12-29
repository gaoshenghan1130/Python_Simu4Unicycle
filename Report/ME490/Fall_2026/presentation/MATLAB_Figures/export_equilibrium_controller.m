function export_equilibrium_controller
repo='/Users/gaoshenghan/Desktop/Matlab_Simu4Unicycle';addpath(fullfile(repo,'MATLAB/Lat/param'));p=LatParam();C=(p.G+p.m_rod*p.g*p.R)/(p.m_rod*p.g);gains=[800 40 20 5];
[t,X]=ode45(@rhs,linspace(0,20,2001),[deg2rad(1);0;0;0],odeset('RelTol',1e-8,'AbsTol',1e-10,'MaxStep',.005));
out=fullfile(repo,'Report/ME490/Fall_2026/presentation/MATLAB_Figures');set(groot,'defaultFigureVisible','off','defaultAxesFontSize',17,'defaultAxesFontName','Times New Roman','defaultTextInterpreter','latex','defaultLegendInterpreter','latex');f=figure('Color','w','Position',[100 100 1150 470]);tiledlayout(1,2,'TileSpacing','compact','Padding','compact');nexttile;plot(t,rad2deg(X(:,1)),'LineWidth',2.5);xlabel('Time (s)');ylabel('$\theta$ (deg)');grid on;nexttile;plot(t,100*X(:,3),'LineWidth',2.5,'DisplayName','$r$');hold on;plot(t,100*C*tan(X(:,1)),'--','LineWidth',2.2,'DisplayName','$r_{eq}(\theta)$');xlabel('Time (s)');ylabel('Rod position (cm)');grid on;legend('Location','best');exportgraphics(f,fullfile(out,'reduced_equilibrium_controller.png'),'Resolution',200);close(f);save(fullfile(out,'reduced_equilibrium_controller.mat'),'t','X','p','gains','C');fprintf('Peak theta %.6g deg; peak rod %.6g m; final theta %.6g deg\n',max(abs(rad2deg(X(:,1)))),max(abs(X(:,3))),rad2deg(X(end,1)));
 function dz=rhs(~,z)
 th=z(1);w=z(2);r=z(3);rd=z(4);m=p.m_rod;R=p.R;g=p.g;s=r-C*tan(th);sd=rd-C/cos(th)^2*w;F=m*g*sin(th)-gains(1)*s-gains(2)*sd+gains(3)*th+gains(4)*w;
 M=[m*(R^2+r^2)+p.m_W*R^2+p.m_B*(R+p.h)^2+p.I_b+p.I_w+p.I_rod,-m*R;-m*R,m];b=[-2*m*r*rd*w+(m*R+p.m_W*R+p.m_B*(R+p.h))*g*sin(th)-m*g*r*cos(th);F+m*r*w^2-m*g*sin(th)];a=M\b;dz=[w;a(1);rd;a(2)];
 end
end
