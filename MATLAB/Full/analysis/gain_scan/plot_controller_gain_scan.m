function figures = plot_controller_gain_scan(report,visible)
%PLOT_CONTROLLER_GAIN_SCAN Theta-only original/best result for each controller.
vis='off';if visible,vis='on';end
names=fieldnames(report.controllers)';
figures=gobjects(1,numel(names));
labels=names;
for k=1:numel(names)
 if strcmp(names{k},'intersection'),labels{k}='Direct intersection';else,labels{k}='Current-state FF';end
end
colors=[.55 .55 .55;.65 .1 .75];
for c=1:numel(names)
 item=report.controllers.(names{c});runs={item.baseline.run,item.best.run};
 figures(c)=figure('Name',[labels{c} ' theta overshoot'],'Color','w','Visible',vis, ...
  'Position',[60+30*c 70+30*c 1100 600]);
 ax=axes('Parent',figures(c));hold(ax,'on');grid(ax,'on');
 legend_names={'Baseline gain',sprintf('Best grid gain #%d',item.best.candidate)};
 for j=1:2
  run=runs{j};
  plot(ax,run.t,rad2deg(run.X(:,7)),'Color',colors(j,:),'LineWidth',1.8,'DisplayName',legend_names{j});
 end
 xlim(ax,[0 min(15,report.options.validation_duration)]);
 xlabel(ax,'t (s)');ylabel(ax,'\theta (deg)');legend(ax,'Location','best');
 title(ax,{sprintf('%s | theta overshoot %.3g -> %.3g deg',labels{c}, ...
  item.baseline.metrics.overshoot_deg,item.best.metrics.overshoot_deg), ...
  sprintf('%d grid points | validated %.0f s | first 15 s shown | B_p=0', ...
  height(item.summary),report.options.validation_duration), ...
  sprintf('theta(0)=%.3g deg | r(0)=%.3g m | yaw rate(0)=%.3g rad/s', ...
  item.replay_config.theta0_deg,item.replay_config.rod0,item.replay_config.yaw_rate0)});
end
end
