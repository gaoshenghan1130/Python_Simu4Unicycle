function plot_3d_recovery_pairs
base=fullfile(fileparts(mfilename('fullpath')),'Unlimited_Straight');out=fullfile(base,'State3D');if ~exist(out,'dir'),mkdir(out);end
red=load(fullfile(base,'Boundary','study.mat'));full=load(fullfile(base,'FullClose','study.mat'));cols=[0 .35 .7;.5 .06 .25];
for model=1:2
 if model==1,s=red;angles=[3 3.5];it=1;ir=3;iw=2;name='reduced';else,s=full;angles=[8.5 9];it=7;ir=9;iw=1;name='full';end
 selected=cell(2,2);allxyz=[];for j=1:2,k=find(s.angles==angles(j));for method=1:2,rr=s.runs{model,k,method};selected{j,method}=rr;allxyz=[allxyz;rad2deg(rr.X(:,it)),rr.X(:,ir),rad2deg(rr.X(:,iw))];end;end
 lo=min([allxyz;0 0 0]);hi=max([allxyz;0 0 0]);pad=.06*max(hi-lo,[1 .01 1]);lo=lo-pad;hi=hi+pad;
 f=figure('Visible','off','Color','w','Position',[50 50 1600 760]);tiledlayout(1,2,'TileSpacing','compact','Padding','compact');
 for j=1:2,nexttile;hold on;h=gobjects(2,1);for method=[2 1],r=selected{j,method};xyz=[rad2deg(r.X(:,it)),r.X(:,ir),rad2deg(r.X(:,iw))];sty='-';if method==1,sty='--';end;h(method)=plot3(xyz(:,1),xyz(:,2),xyz(:,3),sty,'Color',cols(method,:),'LineWidth',2.5);plot3(xyz(end,1),xyz(end,2),xyz(end,3),'o','Color',cols(method,:),'MarkerFaceColor',cols(method,:),'MarkerSize',6,'HandleVisibility','off');end
  r=selected{j,1};plot3(rad2deg(r.X(1,it)),r.X(1,ir),rad2deg(r.X(1,iw)),'ko','MarkerFaceColor','k','MarkerSize',7,'HandleVisibility','off');plot3(0,0,0,'kp','MarkerFaceColor',[.8 .65 .2],'MarkerSize',11,'HandleVisibility','off');
  xlabel('$\theta$ (deg)','Interpreter','latex');ylabel('$r$ (m)','Interpreter','latex');zlabel('$\dot\theta$ (deg/s)','Interpreter','latex');title(sprintf('$\\theta_0=%g^\\circ$',angles(j)),'Interpreter','latex','FontWeight','normal');grid on;box on;view(40,24);xlim([lo(1) hi(1)]);ylim([lo(2) hi(2)]);zlim([lo(3) hi(3)]);legend(h,{'Straight-point LQR','Equilibrium control'},'Location','northoutside','Orientation','horizontal','FontSize',17);
 end
 set(findall(f,'Type','axes'),'FontName','Times New Roman','FontSize',22);exportgraphics(f,fullfile(out,[name '_3d.png']),'Resolution',165);close(f);save(fullfile(out,[name '_pair.mat']),'selected','angles');
end
end
