repo='/Users/gaoshenghan/Desktop/Matlab_Simu4Unicycle';out=fullfile(repo,'Report/ME490/Fall_2026/presentation/MATLAB_Figures/Invariant_Comparison');if ~isfolder(out),mkdir(out);end
invariant_options=struct('forward_duration',4,'run_backward',false,'run_validation',false,'show_figures',false,'plot_comparison',false,'plot_validation',false);run(fullfile(repo,'MATLAB/Full/studies/run_invariant_comparison.m'));save(fullfile(out,'comparison.mat'),'report');
methods={'Linear','Baseline nonlinear','Theta form','Rod','Midpoint','Common three-form combination'};labels={'Linear','$\sigma_3$ form','$\theta$ form','$r$ form','Midpoint','Three-form combination'};[~,sel]=ismember(methods,report.method_names);colors=lines(6);
for mode=1:3
 f=figure('Visible','off','Color','w','Position',[100 100 1400 600]);tiledlayout(1,2,'TileSpacing','compact','Padding','compact');
 for n=1:2
  ax=nexttile;hold on;grid on;data=report.evaluations{n,1};t=data.time;
  if mode<3
   values=data.drift;if mode==2,values=data.residual;end
   for k=1:6,plot(t,values(:,sel(k)),'Color',colors(k,:),'LineWidth',2.3,'DisplayName',labels{k});end;yline(0,'k:','HandleVisibility','off');legend('Location','best','Interpreter','latex','FontSize',14);
   if mode==1,ylabel('Level drift (rad/s)');else,ylabel('Actual residual (rad/s^2)');end
  else
   q=report.cases{n}.runs.forward;V=q.X(:,2)-q.X(:,3).*tan(q.X(:,7));plot(q.t,V,'b-','LineWidth',2.3,'DisplayName','$\dot\phi$ actual');yline(report.cases{n}.design.V,'k--','LineWidth',1.5,'DisplayName','$V_0$ nominal');ylabel('$\dot\phi$ (rad/s)','Interpreter','latex');legend('Location','best','Interpreter','latex','FontSize',16);
  end
  xlabel('Time (s)');title(sprintf('$\\theta_0=%.1f^\\circ$',report.cases{n}.spec(1)),'Interpreter','latex');set(ax,'FontName','Times New Roman','FontSize',18);xlim([0 4]);
 end
 names={'drift','residual','speed'};exportgraphics(f,fullfile(out,[names{mode} '.png']),'Resolution',130);close(f);
end
