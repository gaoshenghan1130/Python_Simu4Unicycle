function plot_lqr_boundary_pair
out=fullfile(fileparts(mfilename('fullpath')),'Unlimited_Straight','Boundary');s=load(fullfile(out,'study.mat'));chosen=[];
for j=1:numel(s.angles)-1
 if s.runs{1,j,1}.metrics.settled_lean && ~s.runs{1,j+1,1}.metrics.settled_lean && s.runs{1,j,2}.metrics.settled_lean && s.runs{1,j+1,2}.metrics.settled_lean,chosen=[j j+1];break;end
end
assert(numel(chosen)==2,'No adjacent recovery pair found');assert(abs(diff(s.angles(chosen))-.5)<1e-8);
cols=[0 .35 .7;.5 .06 .25];names={'Straight-point LQR','Equilibrium control'};f=figure('Visible','off','Color','w','Position',[50 50 1500 620]);tiledlayout(1,2,'TileSpacing','compact','Padding','compact');
for panel=1:2,j=chosen(panel);nexttile;hold on;h=gobjects(2,1);for method=[2 1],r=s.runs{1,j,method};sty='-';if method==1,sty='--';end;h(method)=plot(rad2deg(r.X(:,1)),r.X(:,3),sty,'Color',cols(method,:),'LineWidth',2.5);plot(rad2deg(r.X(end,1)),r.X(end,3),'o','Color',cols(method,:),'MarkerFaceColor',cols(method,:),'HandleVisibility','off');end
 plot(s.angles(j),0,'ko','MarkerFaceColor','k','HandleVisibility','off');grid on;xlabel('$\theta$ (deg)','Interpreter','latex');ylabel('$r$ (m)','Interpreter','latex');if panel==1,ttl='LQR recovers';else,ttl='LQR loses upright recovery';end;title(sprintf('%s: $\\theta_0=%g^\\circ$',ttl,s.angles(j)),'Interpreter','latex','FontWeight','normal');legend(h,names,'Location','northwest','FontSize',17);xlim([-5 87]);ylim([-.05 1.45]);
end
set(findall(f,'Type','axes'),'FontName','Times New Roman','FontSize',22);exportgraphics(f,fullfile(out,'boundary_pair.png'),'Resolution',160);close(f);pair_angles=s.angles(chosen);selected=s.runs(1,chosen,:);save(fullfile(out,'selected_pair.mat'),'pair_angles','selected');fid=fopen(fullfile(out,'selected_pair.json'),'w');fprintf(fid,'%s',jsonencode(struct('angles_deg',pair_angles,'metrics',{{selected{1}.metrics,selected{2}.metrics,selected{3}.metrics,selected{4}.metrics}})));fclose(fid);disp(pair_angles);
end
