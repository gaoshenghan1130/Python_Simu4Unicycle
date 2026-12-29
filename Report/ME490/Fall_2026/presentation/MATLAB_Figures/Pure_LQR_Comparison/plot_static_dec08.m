function plot_static_dec08
root=fileparts(mfilename('fullpath'));out=fullfile(root,'Static_Dec08');if ~exist(out,'dir'),mkdir(out);end
s=load(fullfile(root,'Plain_Full_LQR','study.mat'));angle=3.5;j=find(s.angles==angle);rr=s.runs(j,:);p=s.d.p;xe=zeros(12,1);xe(2)=s.d.V;x0=xe;x0(7)=deg2rad(angle);checks=[];
for m=1:2
 [t,X]=ode15s(@(t,x)model_rhs(t,x,control(x,m),p),[0 15],x0,odeset('RelTol',1e-10,'AbsTol',1e-12,'MaxStep',.005));
 checks(m,:)=[m,max(abs(rad2deg(X(:,7)))),rad2deg(X(end,7)),abs(rad2deg(X(end,7)-rr{m}.X(end,7)))];assert(checks(m,4)<.01);rr{m}.t=t;rr{m}.X=X;
end
assert(abs(checks(1,3))>3 && abs(checks(2,3))<.01);writematrix(checks,fullfile(out,'verification.csv'));save(fullfile(out,'selected.mat'),'rr','angle','checks');cols=[0 .25 .65;.65 .06 .30];
f=figure('Visible','off','Color','w','Position',[50 50 1550 720]);tiledlayout(1,3,'TileSpacing','compact','Padding','compact');for v=1:3,nexttile;hold on;for m=1:2,r=rr{m};if v==1,y=rad2deg(r.X(:,7));elseif v==2,y=r.X(:,3)./cos(r.X(:,7));else,y=r.X(:,9);end;plot(r.t,y,'Color',cols(m,:),'LineWidth',2.9);plot(r.t(end),y(end),'o','MarkerFaceColor',cols(m,:),'Color',cols(m,:),'HandleVisibility','off');end;grid on;xlabel('Time (s)');labels={'Lean angle (deg)','Yaw rate (rad/s)','Mass position (m)'};ylabel(labels{v});xlim([0 15]);if v==1,yline(0,':','Upright','HandleVisibility','off');end;end;legend({'Pure LQR','Equilibrium control'},'Location','best');set(findall(f,'Type','axes'),'FontName','Times New Roman','FontSize',26);exportgraphics(f,fullfile(out,'time_response.png'),'Resolution',150);close(f);
xyz=[];for m=1:2,r=rr{m};xyz=[xyz;rad2deg(r.X(:,7)),r.X(:,3)./cos(r.X(:,7)),r.X(:,9)];end;lo=min([xyz;0 0 0]);hi=max([xyz;0 0 0]);pad=.10*max(hi-lo,[1 .05 .01]);lo=lo-pad;hi=hi+pad;
[TH,OM]=meshgrid(linspace(deg2rad(lo(1)),deg2rad(hi(1)),65),linspace(lo(2),hi(2),65));RE=eigenline_reference(TH,OM,s.d);RE(RE<lo(3)|RE>hi(3))=NaN;[TI,RI]=meshgrid(linspace(deg2rad(lo(1)),deg2rad(hi(1)),65),linspace(lo(3),hi(3),45));C0=s.d.kappa*deg2rad(angle);OI=(C0-s.d.kappa*TI)./cos(TI);OI(OI<lo(2)|OI>hi(2))=NaN;
for stage=1:2
 f=figure('Visible','off','Color','w','Position',[50 50 1200 800]);ax=axes(f);hold on;he=surf(rad2deg(TH),OM,RE,'FaceColor',[.12 .48 .95],'FaceAlpha',.17,'EdgeColor','none');if stage==2,hiobj=surf(rad2deg(TI),OI,RI,'FaceColor',[1 .77 .12],'FaceAlpha',.23,'EdgeColor','none');end
 hl=gobjects(2,1);for m=1:2,r=rr{m};xx=rad2deg(r.X(:,7));yy=r.X(:,3)./cos(r.X(:,7));zz=r.X(:,9);hl(m)=plot3(xx,yy,zz,'Color',cols(m,:),'LineWidth',3.5);plot3(xx(end),yy(end),zz(end),'o','Color',cols(m,:),'MarkerFaceColor',cols(m,:),'MarkerSize',10,'HandleVisibility','off');end
 plot3(angle,0,0,'ks','MarkerFaceColor','k','MarkerSize',8,'HandleVisibility','off');xlabel('$\theta$ (deg)','Interpreter','latex');ylabel('$\dot\psi$ (rad/s)','Interpreter','latex');zlabel('$r$ (m)','Interpreter','latex');grid on;box on;view(-42,23);xlim([lo(1) hi(1)]);ylim([lo(2) hi(2)]);zlim([lo(3) hi(3)]);set(ax,'FontName','Times New Roman','FontSize',25);if stage==1,legend([hl;he],{'Pure LQR','Equilibrium control','Equilibrium surface'},'Location','northoutside','NumColumns',3,'FontSize',21);else,legend([hl;he;hiobj],{'Pure LQR','Equilibrium control','Equilibrium surface','Initial linear invariant level'},'Location','northoutside','NumColumns',2,'FontSize',21);end;exportgraphics(f,fullfile(out,sprintf('surface_%d.png',stage)),'Resolution',140);close(f);
end
 function u=control(x,m)
 if m==1,F=-s.bestK*s.S*(x-xe);else,uu=balance_feedforward_control(x,s.d,'state',s.cfg);F=uu(1);end
 u=[F;p.BP*s.d.V-s.Kl*[x(2)-s.d.V;x(5);x(10)]];
 end
 function n=shortname(m),if m==1,n='LQR';else,n='EQ';end,end
end
