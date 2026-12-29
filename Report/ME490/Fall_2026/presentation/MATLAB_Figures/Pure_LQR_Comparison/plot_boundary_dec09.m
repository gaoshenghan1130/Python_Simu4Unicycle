function plot_boundary_dec09
base=fileparts(mfilename('fullpath'));out=fullfile(base,'Boundary_Dec09');a=load(fullfile(out,'candidate.mat'));s=a.s;p=s.d.p;xe=zeros(12,1);xe(2)=s.d.V;angles=[18.5 19];runs=cell(2,2);checks=[];cols=[0 .25 .65;.65 .06 .30];
for k=1:2
 x0=xe;x0(7)=deg2rad(angles(k));x0(9)=eigenline_reference(x0(7),0,s.d);
 for m=1:2
 opts=odeset('RelTol',1e-10,'AbsTol',1e-12,'MaxStep',.01,'Events',@stop);if m==1,opts=odeset(opts,'Jacobian',@(t,x)jac(x,m));end
 [t,X]=ode15s(@(t,x)model_rhs(t,x,ctrl(x,m),p),[0 120],x0,opts);tail=t>110;span=max(rad2deg(X(tail,7)))-min(rad2deg(X(tail,7)));checks=[checks;angles(k) m t(end) span max(abs(X(tail,1))) rad2deg(X(end,7)) x0(9)];runs{k,m}=struct('t',t,'X',X,'x0',x0);fprintf('CHECK th%g m%d t%g span%g final%g\n',angles(k),m,t(end),span,rad2deg(X(end,7)));
 end
end
assert(checks(1,4)<.1&&checks(3,4)>5&&checks(2,4)<.1&&checks(4,4)<.1);save(fullfile(out,'presentation_runs.mat'),'runs','checks','angles','s');writematrix(checks,fullfile(out,'presentation_checks.csv'));
f=figure('Visible','off','Color','w','Position',[50 50 1550 700]);tiledlayout(1,2,'TileSpacing','compact','Padding','compact');
for k=1:2,nexttile;hold on;for m=1:2,r=runs{k,m};plot(r.t,rad2deg(r.X(:,7)),'Color',cols(m,:),'LineWidth',2.7);end;grid on;xlabel('Time (s)');ylabel('Lean angle (deg)');title(sprintf('$\\theta_0=%.1f^\\circ$',angles(k)),'Interpreter','latex','FontWeight','normal');xlim([0 120]);ylim([-15 90]);yline(0,':','HandleVisibility','off');legend({'Pure LQR','Equilibrium control'},'Location','northwest','FontSize',24);end;set(findall(f,'Type','axes'),'FontName','Times New Roman','FontSize',27);exportgraphics(f,fullfile(out,'time_boundary.png'),'Resolution',150);close(f);
rr=runs(2,:);xyz=[];for m=1:2,r=rr{m};xyz=[xyz;rad2deg(r.X(:,7)),r.X(:,3)./cos(r.X(:,7)),r.X(:,9)];end;lo=min([xyz;0 0 0]);hi=max([xyz;0 0 0]);pad=.10*max(hi-lo,[1 .05 .01]);lo=lo-pad;hi=hi+pad;
[TH,OM]=meshgrid(linspace(deg2rad(lo(1)),deg2rad(hi(1)),100),linspace(lo(2),hi(2),100));aa=p.mr.*OM.^2.*sin(TH).*cos(TH);bb=p.g*p.mr.*cos(TH)-s.d.V*p.R*p.mr.*OM.*sin(TH)+p.R*p.mr.*OM.^2.*cos(2*TH);cc=-s.d.GT.*sin(TH)-s.d.V*s.d.H.*OM.*cos(TH)+s.d.KT.*OM.^2.*sin(TH).*cos(TH);D=bb.^2-4*aa.*cc;RE=NaN(size(D));ok=D>=0;RE(ok)=-2*cc(ok)./(bb(ok)+sqrt(D(ok)));RE(RE<lo(3)|RE>hi(3))=NaN;
[TI,RI]=meshgrid(linspace(deg2rad(lo(1)),deg2rad(hi(1)),80),linspace(lo(3),hi(3),65));C0=s.d.kappa*deg2rad(angles(2));OI=(C0-s.d.kappa*TI)./cos(TI);OI(OI<lo(2)|OI>hi(2))=NaN;
for stage=1:2
 f=figure('Visible','off','Color','w','Position',[50 50 1200 800]);ax=axes(f);hold on;he=surf(rad2deg(TH),OM,RE,'FaceColor',[.12 .48 .95],'FaceAlpha',.14,'EdgeColor','none');if stage==2,hiobj=surf(rad2deg(TI),OI,RI,'FaceColor',[1 .77 .12],'FaceAlpha',.22,'EdgeColor','none');end;hl=gobjects(2,1);
 for m=1:2,r=rr{m};xx=rad2deg(r.X(:,7));yy=r.X(:,3)./cos(r.X(:,7));zz=r.X(:,9);hl(m)=plot3(xx,yy,zz,'Color',cols(m,:),'LineWidth',2.7);plot3(xx(end),yy(end),zz(end),'o','Color',cols(m,:),'MarkerFaceColor',cols(m,:),'MarkerSize',9,'HandleVisibility','off');end
 plot3(angles(2),0,rr{1}.x0(9),'ks','MarkerFaceColor','k','MarkerSize',9,'HandleVisibility','off');xlabel('$\theta$ (deg)','Interpreter','latex');ylabel('$\dot\psi$ (rad/s)','Interpreter','latex');zlabel('$r$ (m)','Interpreter','latex');grid on;box on;view(-42,23);xlim([lo(1) hi(1)]);ylim([lo(2) hi(2)]);zlim([lo(3) hi(3)]);set(ax,'FontName','Times New Roman','FontSize',25);if stage==1,legend([hl;he],{'Pure LQR','Equilibrium control','Equilibrium surface'},'Location','northoutside','NumColumns',3,'FontSize',21);else,legend([hl;he;hiobj],{'Pure LQR','Equilibrium control','Equilibrium surface','Initial linear invariant level'},'Location','northoutside','NumColumns',2,'FontSize',21);end;exportgraphics(f,fullfile(out,sprintf('surface_%d.png',stage)),'Resolution',140);close(f);
end
 function J=jac(x,m),J=zeros(12);for jj=1:12,z=x;z(jj)=z(jj)+1i*1e-20;J(:,jj)=imag(model_rhs(0,z,ctrl(z,m),p))/1e-20;end,end
 function u=ctrl(x,m),if m==1,F=-s.bestK*s.S*(x-xe);else,uu=balance_feedforward_control(x,s.d,'state',s.cfg);F=uu(1);end;u=[F;p.BP*s.d.V-s.Kl*[x(2)-s.d.V;x(5);x(10)]];end
 function [v,term,dir]=stop(~,x),v=[deg2rad(85)-abs(x(7));deg2rad(85)-abs(x(10))];term=[1;1];dir=[-1;-1];end
end
