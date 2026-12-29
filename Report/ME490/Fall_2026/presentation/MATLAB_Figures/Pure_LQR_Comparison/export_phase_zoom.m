function export_phase_zoom
out=fileparts(mfilename('fullpath'));s=load(fullfile(out,'comparison.mat'));j=find(abs(s.reduced_grid-.5)<1e-10,1);cols=[0 .35 .7;.5 .06 .25];
f=figure('Visible','off','Color','w','Position',[50 50 1450 620]);tiledlayout(1,2,'TileSpacing','compact','Padding','compact');
for panel=1:2
 nexttile;hold on;h=gobjects(2,1);for k=[2 1],rr=s.reduced_runs{j,k};if k==1,sty='--';else,sty='-';end;h(k)=plot(rad2deg(rr.X(:,1)),100*rr.X(:,3),sty,'Color',cols(k,:),'LineWidth',2.7);end
 xlabel('$\theta$ (deg)','Interpreter','latex');ylabel('$r$ (cm)','Interpreter','latex');grid on;
 if panel==1,title('Full trajectory','FontWeight','normal');legend(h,{'Pure LQR','Equilibrium control'},'Location','best','FontSize',18);else,title('Zoom near the largest excursion','FontWeight','normal');xlim([3.3 4]);ylim([5.5 6.5]);end
end
set(findall(f,'Type','axes'),'FontName','Times New Roman','FontSize',22);exportgraphics(f,fullfile(out,'reduced_phase_zoom.png'),'Resolution',160);close(f);
end
