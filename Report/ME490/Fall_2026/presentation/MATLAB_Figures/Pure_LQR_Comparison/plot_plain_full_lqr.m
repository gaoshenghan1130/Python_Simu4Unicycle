function plot_plain_full_lqr
out=fullfile(fileparts(mfilename('fullpath')),'Plain_Full_LQR');s=load(fullfile(out,'study.mat'));cols=[0 .35 .7;.5 .06 .25];angles=[.5 1];selected=cell(2,2);allxyz=[];
for j=1:2,k=find(s.angles==angles(j));for method=1:2,r=s.runs{k,method};selected{j,method}=r;allxyz=[allxyz;rad2deg(r.X(:,7)),r.X(:,9),rad2deg(r.X(:,1))];end;end
lo=min([allxyz;0 0 0]);hi=max([allxyz;0 0 0]);pad=.07*max(hi-lo,[1 .01 1]);lo=lo-pad;hi=hi+pad;
f=figure('Visible','off','Color','w','Position',[50 50 1600 760]);tiledlayout(1,2,'TileSpacing','compact','Padding','compact');
for j=1:2,nexttile;hold on;h=gobjects(2,1);for method=[2 1],r=selected{j,method};xyz=[rad2deg(r.X(:,7)),r.X(:,9),rad2deg(r.X(:,1))];sty='-';if method==1,sty='--';end;h(method)=plot3(xyz(:,1),xyz(:,2),xyz(:,3),sty,'Color',cols(method,:),'LineWidth',2.5);plot3(xyz(end,1),xyz(end,2),xyz(end,3),'o','MarkerFaceColor',cols(method,:),'Color',cols(method,:),'MarkerSize',7,'HandleVisibility','off');end
r=selected{j,1};plot3(angles(j),0,0,'ko','MarkerFaceColor','k','MarkerSize',7,'HandleVisibility','off');plot3(0,0,0,'kp','MarkerFaceColor',[.8 .65 .2],'MarkerSize',12,'HandleVisibility','off');
xlabel('$\theta$ (deg)','Interpreter','latex');ylabel('$r$ (m)','Interpreter','latex');zlabel('$\dot\theta$ (deg/s)','Interpreter','latex');title(sprintf('$\\theta_0=%g^\\circ$',angles(j)),'Interpreter','latex','FontWeight','normal');grid on;box on;view(40,24);xlim([lo(1) hi(1)]);ylim([lo(2) hi(2)]);zlim([lo(3) hi(3)]);legend(h,{'Pure balance LQR','Equilibrium control'},'Location','northoutside','Orientation','horizontal','FontSize',17);
end
set(findall(f,'Type','axes'),'FontName','Times New Roman','FontSize',22);exportgraphics(f,fullfile(out,'plain_full_3d.png'),'Resolution',165);close(f);
% Tight tolerance rerun for the two plotted initial conditions.
p=s.d.p;xe=zeros(12,1);xe(2)=s.d.V;checks=[];
for j=1:2,for method=1:2,x0=xe;x0(7)=deg2rad(angles(j));[t,X]=ode15s(@(t,x)model_rhs(t,x,ctrl(x,method),p),[0 15],x0,odeset('RelTol',1e-10,'AbsTol',1e-12,'MaxStep',.005));r=selected{j,method};df=abs(rad2deg(X(end,7))-r.metrics.final_lean_deg);dp=abs(max(abs(rad2deg(X(:,7))))-r.metrics.peak_lean_deg);assert(df<1e-4&&dp<.02);checks=[checks;angles(j) method df dp];end;end
writematrix(checks,fullfile(out,'selected_validation.csv'));disp(checks);
 function u=ctrl(x,method)
 if method==1,F=-s.bestK*s.S*(x-xe);else,uu=balance_feedforward_control(x,s.d,'state',s.cfg);F=uu(1);end;u=[F;p.BP*s.d.V-s.Kl*[x(2)-s.d.V;x(5);x(10)]];
 end
end
