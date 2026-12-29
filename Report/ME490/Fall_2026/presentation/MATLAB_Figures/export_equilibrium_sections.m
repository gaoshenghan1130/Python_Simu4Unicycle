repo='/Users/gaoshenghan/Desktop/Matlab_Simu4Unicycle';addpath(genpath(fullfile(repo,'MATLAB/Full')));out=fullfile(repo,'Report/ME490/Fall_2026/presentation/MATLAB_Figures/Research_Story');
set(groot,'defaultFigureVisible','off','defaultAxesFontSize',18,'defaultAxesFontName','Times New Roman','defaultTextInterpreter','latex','defaultLegendInterpreter','latex');
p=model_parameters();R=p.R;mr=p.mr;g=p.g;V=1.2/R;c=p.JPz+p.JR+p.JW2;Gl=g*(R*(p.mp+p.mw)+p.h*p.mp);L=p.JW1+R^2*(p.mp+p.mw)+R*p.h*p.mp;GT=Gl+R*mr*g;H=L+R^2*mr;KT=c-p.JPy-p.mp*p.h^2-R*p.mp*p.h-H;
[th,om]=meshgrid(deg2rad(linspace(-5,5,120)),linspace(-.5,.5,120));aa=mr*om.^2.*sin(th).*cos(th);bb=g*mr*cos(th)-V*R*mr*om.*sin(th)+R*mr*om.^2.*cos(2*th);cc=-GT*sin(th)-V*H*om.*cos(th)+KT*om.^2.*sin(th).*cos(th);disc=bb.^2-4*aa.*cc;rr=nan(size(th));ok=disc>=0;rr(ok)=-2*cc(ok)./(bb(ok)+sqrt(disc(ok)));rr(abs(rr)>.16)=NaN;
f=figure('Color','w','Position',[100 100 1150 700]);surf(rad2deg(th),om,100*rr,'EdgeColor','none','FaceColor',[.68 .72 .78],'FaceAlpha',.42,'HandleVisibility','off');hold on;
t=deg2rad(linspace(-5,5,301));a=KT*sin(t).*cos(t);b=-V*H*cos(t);d=-GT*sin(t);o=-2*d./(b-sqrt(b.^2-4*a.*d));
plot3(rad2deg(t),o,zeros(size(t)),'Color',[.68 .12 .22],'LineWidth',4,'DisplayName','$r=0$: bank and yaw rate');
o2=linspace(-.5,.5,301);r2=V*H*o2./(mr*(g+R*o2.^2));plot3(zeros(size(o2)),o2,100*r2,'Color',[0 .48 .52],'LineWidth',4,'DisplayName','$\theta=0$: yaw rate and rod offset');
% Arrowheads indicate increasing yaw rate along each exact equilibrium section.
j=110;quiver3(rad2deg(t(j)),o(j),0,rad2deg(t(j-15)-t(j)),o(j-15)-o(j),0,0,'Color',[.68 .12 .22],'LineWidth',3,'MaxHeadSize',2,'HandleVisibility','off');j=210;quiver3(0,o2(j),100*r2(j),0,o2(j+18)-o2(j),100*(r2(j+18)-r2(j)),0,'Color',[0 .48 .52],'LineWidth',3,'MaxHeadSize',2,'HandleVisibility','off');
xlabel('$\theta$ (deg)');ylabel('$\dot\psi$ (rad/s)');zlabel('$r_e$ (cm)');grid on;view(-42,24);legend('Location','northoutside','FontSize',19);exportgraphics(f,fullfile(out,'equilibrium_sections.png'),'Resolution',140);close(f);
