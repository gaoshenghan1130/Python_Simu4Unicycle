function export_overshoot_slides
out=fullfile(fileparts(mfilename('fullpath')),'Overshoot_Tuned');s=load(fullfile(out,'comparison.mat'));names={'Pure LQR','Equilibrium control'};colors=[0 .35 .7;.5 .06 .25];
for model={'reduced','full'}
 label=model{1};if strcmp(label,'reduced'),runs=s.reduced_runs;ag=s.reduced_grid;init=.5;ti=1;ri=3;else,runs=s.full_runs;ag=s.full_grid;init=1.5;ti=7;ri=9;end
 idx=find(abs(ag-init)<1e-10,1);
 f=figure('Visible','off','Color','w','Position',[50 50 1250 540]);tiledlayout(1,2,'TileSpacing','compact','Padding','compact');
 for panel=1:2
  nexttile;hold on;hh=gobjects(2,1);
  for k=[2 1],rr=runs{idx,k};if k==1,sty='--';else,sty='-';end
   if panel==1&&strcmp(label,'full'),xx=rad2deg(rr.X(:,ti));yy=100*rr.X(:,ri);
   elseif panel==1,xx=rr.t;yy=rad2deg(rr.X(:,ti));
   else,xx=rr.t;yy=100*rr.X(:,ri);end
   hh(k)=plot(xx,yy,sty,'Color',colors(k,:),'LineWidth',2.5);
  end
  if panel==1&&strcmp(label,'full'),xlabel('$\theta$ (deg)','Interpreter','latex');ylabel('$r$ (cm)','Interpreter','latex');yline(7.5,'k:');yline(-7.5,'k:');
  elseif panel==1,xlabel('Time (s)');ylabel('$\theta$ (deg)','Interpreter','latex');xlim([0 3]);
  else,xlabel('Time (s)');ylabel('$r$ (cm)','Interpreter','latex');yline(7.5,'k:');yline(-7.5,'k:');xlim([0 3]);end
  grid on;if panel==1,legend(hh,names,'Location','best','FontSize',16);end
 end
 set(findall(f,'Type','axes'),'FontName','Times New Roman','FontSize',20);exportgraphics(f,fullfile(out,[label '_slide.png']),'Resolution',160);close(f);
 if strcmp(label,'reduced')
  f=figure('Visible','off','Color','w','Position',[50 50 1000 550]);hold on;for k=[2 1],rr=runs{idx,k};if k==1,sty='--';else,sty='-';end;hh(k)=plot(rad2deg(rr.X(:,1)),100*rr.X(:,3),sty,'Color',colors(k,:),'LineWidth',2.5);end
  yline(7.5,'k:');yline(-7.5,'k:');xlabel('$\theta$ (deg)','Interpreter','latex');ylabel('$r$ (cm)','Interpreter','latex');grid on;legend(hh,names,'Location','best','FontSize',17);set(gca,'FontName','Times New Roman','FontSize',21);exportgraphics(f,fullfile(out,'reduced_state.png'),'Resolution',160);close(f);
 end
end
% Zoom the positive lean-only recovery scan around each observed boundary.
f=figure('Visible','off','Color','w','Position',[50 50 1400 520]);tiledlayout(1,2,'TileSpacing','compact','Padding','compact');
for j=1:2
 nexttile;hold on;if j==1,ag=s.reduced_grid;runs=s.reduced_runs;label='Reduced model';xl=[.45 .75];else,ag=s.full_grid;runs=s.full_runs;label='Full model';xl=[1.4 2.4];end
 for k=1:2,ok=cellfun(@(x)x.metrics.recovered,runs(:,k));scatter(ag(ok),k*ones(1,sum(ok)),70,[.1 .5 .3],'filled');scatter(ag(~ok),k*ones(1,sum(~ok)),80,[.75 .15 .2],'x','LineWidth',2);end
 yticks([1 2]);yticklabels(names);ylim([.5 2.5]);xlim(xl);xlabel('Initial lean (deg)');title(label,'FontWeight','normal');grid on;
end
set(findall(f,'Type','axes'),'FontName','Times New Roman','FontSize',21);exportgraphics(f,fullfile(out,'sweep_slide.png'),'Resolution',160);close(f);
end
