function plot_full_geometry
% Full-model trajectories over equilibrium and initial linear-invariant levels.
out=fullfile(fileparts(mfilename('fullpath')),'Plain_Full_LQR');s=load(fullfile(out,'study.mat'));cols=[0 .35 .7;.5 .06 .25];angles=[.5 1];selected=cell(2,2);xyzall=[];
for j=1:2,k=find(s.angles==angles(j));for method=1:2,r=s.runs{k,method};selected{j,method}=r;xyzall=[xyzall;rad2deg(r.X(:,7)),r.X(:,3)./cos(r.X(:,7)),r.X(:,9)];end;end
lo=min([xyzall;0 0 0]);hi=max([xyzall;0 0 0]);pad=.12*max(hi-lo,[1 .05 .01]);lo=lo-pad;hi=hi+pad;
[TH,OM]=meshgrid(linspace(deg2rad(lo(1)),deg2rad(hi(1)),41),linspace(lo(2),hi(2),41));RE=eigenline_reference(TH,OM,s.d);RE(RE<lo(3)|RE>hi(3))=NaN;
f=figure('Visible','off','Color','w','Position',[50 50 1650 800]);tiledlayout(1,2,'TileSpacing','compact','Padding','compact');surfchecks=[];
for j=1:2,nexttile;hold on;C0=s.d.kappa*deg2rad(angles(j));
 he=surf(rad2deg(TH),OM,RE,'FaceColor',[.15 .65 .55],'FaceAlpha',.18,'EdgeColor','none');
 [TI,RI]=meshgrid(linspace(deg2rad(lo(1)),deg2rad(hi(1)),41),linspace(lo(3),hi(3),31));OI=(C0-s.d.kappa*TI)./cos(TI);OI(OI<lo(2)|OI>hi(2))=NaN;
 hiobj=surf(rad2deg(TI),OI,RI,'FaceColor',[.6 .6 .67],'FaceAlpha',.19,'EdgeColor','none');
 % Intersection highlights compatible equilibria; it is not imposed on LQR.
 tt=linspace(deg2rad(lo(1)),deg2rad(hi(1)),400);oo=(C0-s.d.kappa*tt)./cos(tt);rr=eigenline_reference(tt,oo,s.d);ok=oo>=lo(2)&oo<=hi(2)&rr>=lo(3)&rr<=hi(3);rr(~ok)=NaN;plot3(rad2deg(tt),oo,rr,':','Color',[.25 .25 .25],'LineWidth',1.8,'HandleVisibility','off');
 h=gobjects(2,1);for method=[2 1],r=selected{j,method};xx=rad2deg(r.X(:,7));yy=r.X(:,3)./cos(r.X(:,7));zz=r.X(:,9);sty='-';if method==1,sty='--';end;h(method)=plot3(xx,yy,zz,sty,'Color',cols(method,:),'LineWidth',3.4);plot3(xx(end),yy(end),zz(end),'o','MarkerFaceColor',cols(method,:),'Color',cols(method,:),'MarkerSize',7,'HandleVisibility','off');end
 plot3(angles(j),0,0,'ko','MarkerFaceColor','k','MarkerSize',7,'HandleVisibility','off');plot3(0,0,0,'kp','MarkerFaceColor',[.8 .65 .2],'MarkerSize',11,'HandleVisibility','off');
 xlabel('$\theta$ (deg)','Interpreter','latex');ylabel('$\dot\psi$ (rad/s)','Interpreter','latex');zlabel('$r$ (m)','Interpreter','latex');title(sprintf('$\\theta_0=%g^\\circ$',angles(j)),'Interpreter','latex','FontWeight','normal');grid on;box on;view(-40,25);xlim([lo(1) hi(1)]);ylim([lo(2) hi(2)]);zlim([lo(3) hi(3)]);
 legend([h;he;hiobj],{'Pure balance LQR','Equilibrium control','Equilibrium surface','Linear invariant level'},'Location','northoutside','NumColumns',2,'FontSize',20);
 residual=OI.*cos(TI)+s.d.kappa*TI-C0;v=abs(residual(isfinite(residual)));assert(max(v)<1e-12);surfchecks=[surfchecks;j C0 max(v)];
end
set(findall(f,'Type','axes'),'FontName','Times New Roman','FontSize',24);exportgraphics(f,fullfile(out,'full_geometry_3d.png'),'Resolution',170);close(f);writematrix(surfchecks,fullfile(out,'geometry_checks.csv'));
% Separate formula asset for accurate professional notation if needed later.
save(fullfile(out,'geometry_surfaces.mat'),'TH','OM','RE','angles','lo','hi');
end
