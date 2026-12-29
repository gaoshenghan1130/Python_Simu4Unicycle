function plot_notes_dec07
root=fileparts(mfilename('fullpath'));out=fullfile(root,'Notes_Dec07');if ~exist(out,'dir'),mkdir(out);end
s=load(fullfile(root,'Plain_Full_LQR','study.mat'));cols=[0 .25 .65;.65 .06 .30];j=find(s.angles==1);rr=s.runs(j,:);
f=figure('Visible','off','Color','w','Position',[50 50 1450 720]);tiledlayout(1,3,'TileSpacing','compact','Padding','compact');
for v=1:3,nexttile;hold on;for m=1:2,r=rr{m};if v==1,y=rad2deg(r.X(:,7));elseif v==2,y=r.X(:,3)./cos(r.X(:,7));else,y=r.X(:,9);end;plot(r.t,y,'Color',cols(m,:),'LineWidth',2.8);end;grid on;xlabel('Time (s)');labels={'Lean angle (deg)','Yaw rate (rad/s)','Mass position (m)'};ylabel(labels{v});end
legend({'Pure LQR','Equilibrium control'},'Location','best');set(findall(f,'Type','axes'),'FontName','Times New Roman','FontSize',24);exportgraphics(f,fullfile(out,'time_response.png'),'Resolution',140);close(f);
xyz=[];for m=1:2,r=rr{m};xyz=[xyz;rad2deg(r.X(:,7)),r.X(:,3)./cos(r.X(:,7)),r.X(:,9)];end
lo=min([xyz;0 0 0]);hi=max([xyz;0 0 0]);pad=.12*max(hi-lo,[1 .05 .01]);lo=lo-pad;hi=hi+pad;
[TH,OM]=meshgrid(linspace(deg2rad(lo(1)),deg2rad(hi(1)),45),linspace(lo(2),hi(2),45));RE=eigenline_reference(TH,OM,s.d);RE(RE<lo(3)|RE>hi(3))=NaN;
[TI,RI]=meshgrid(linspace(deg2rad(lo(1)),deg2rad(hi(1)),45),linspace(lo(3),hi(3),35));C0=s.d.kappa*deg2rad(1);OI=(C0-s.d.kappa*TI)./cos(TI);OI(OI<lo(2)|OI>hi(2))=NaN;
for stage=1:2
 f=figure('Visible','off','Color','w','Position',[50 50 1000 650]);ax=axes(f);hold(ax,'on');he=surf(rad2deg(TH),OM,RE,'FaceColor',[.12 .48 .95],'FaceAlpha',.23,'EdgeColor','none');
 if stage==2,hiobj=surf(rad2deg(TI),OI,RI,'FaceColor',[1 .77 .12],'FaceAlpha',.30,'EdgeColor','none');end
 hl=gobjects(2,1);hm=gobjects(2,1);for m=1:2,hl(m)=plot3(NaN,NaN,NaN,'Color',cols(m,:),'LineWidth',3);hm(m)=plot3(NaN,NaN,NaN,'o','Color',cols(m,:),'MarkerFaceColor',cols(m,:),'MarkerSize',9,'HandleVisibility','off');end
 plot3(1,0,0,'ko','MarkerFaceColor','k','MarkerSize',8,'HandleVisibility','off');xlabel('$\theta$ (deg)','Interpreter','latex');ylabel('$\dot\psi$ (rad/s)','Interpreter','latex');zlabel('$r$ (m)','Interpreter','latex');grid on;box on;view(-40,25);xlim(lo(1)+[0 hi(1)-lo(1)]);ylim([lo(2) hi(2)]);zlim([lo(3) hi(3)]);set(ax,'FontName','Times New Roman','FontSize',22);
 if stage==1,legend([hl;he],{'Pure LQR','Equilibrium control','Equilibrium surface'},'Location','northoutside','NumColumns',3,'FontSize',18);else,legend([hl;he;hiobj],{'Pure LQR','Equilibrium control','Equilibrium surface','Linear invariant level'},'Location','northoutside','NumColumns',2,'FontSize',18);end
 ts=[linspace(0,1,14),linspace(1.2,4,12),linspace(5,20,10)];
 for k=1:numel(ts),for m=1:2,r=rr{m};ix=find(r.t<=ts(k));if isempty(ix),ix=1;end;x=rad2deg(r.X(ix,7));y=r.X(ix,3)./cos(r.X(ix,7));z=r.X(ix,9);set(hl(m),'XData',x,'YData',y,'ZData',z);set(hm(m),'XData',x(end),'YData',y(end),'ZData',z(end));end;title(sprintf('Physical time t = %.2f s',ts(k)),'FontSize',23,'FontWeight','normal');drawnow;exportgraphics(f,fullfile(out,sprintf('stage%d_%03d.png',stage,k)),'Resolution',90);end
 close(f);
end
end
