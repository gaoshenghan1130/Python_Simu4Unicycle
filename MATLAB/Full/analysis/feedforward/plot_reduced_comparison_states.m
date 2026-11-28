function fig = plot_reduced_comparison_states(study,visible,selected_modes)
%PLOT_REDUCED_COMPARISON_STATES Overlay all 12 full-plant states and inputs.
vis='off';if visible,vis='on';end
d=study.design;
is_sliding=isfield(study.config,'controller_kind')&&strcmp(study.config.controller_kind,'sliding');
fig=figure('Name','Reduced controllers: state histories','Visible',vis, ...
 'Color','w','Position',[30 30 1600 1050]);
tl=tiledlayout(fig,4,4,'TileSpacing','compact','Padding','compact');
labels={'\sigma_1 (rad/s)','\sigma_2 (rad/s)','\sigma_3 (rad/s)', ...
 '\sigma_r (m/s)','\sigma_g (rad/s)','\psi (deg)','\theta (deg)', ...
 '\phi (deg)','r (m)','\gamma (deg)','x_G (m)','y_G (m)', ...
 'F (N)','M_2 (N m)','Forward speed (m/s)','\sigma_3 + \kappa\theta - C_0 (rad/s)'};
ax=gobjects(1,16);
for j=1:16
 ax(j)=nexttile(tl);hold(ax(j),'on');grid(ax(j),'on');
 xlabel(ax(j),'t (s)');ylabel(ax(j),labels{j});
end
modes={'eigenline','fixed'};names={'Affine eigenline LQR','Reduced balancing LQR'};
heading='Two reduced-model controllers | common target';
if strcmp(study.config.comparison,'feedforward')
 modes={'fixed','state'};names={'Fixed-equilibrium FF','Current-state FF'};
 heading='Fixed versus current-state feedforward';
end
if study.config.include_intersection
 modes={'intersection'};names={'Equilibrium-sheet controller'};
 heading='Equilibrium-sheet feedback | original linear invariant residual';
end
colors=[.85 .15 .1;.05 .3 .85;.65 .1 .75];styles={'-','--','-.'};
if study.config.include_intersection,colors=[.65 .1 .75];styles={'-'};end
if is_sliding
 names={'Continuous intersection feedback'};heading='Fast normal / slow point feedback';
 if study.config.position_enable
  heading=sprintf('Fast normal / slow point feedback | target lean %.3g deg',study.config.target_theta_deg);
 end
end
if isfield(study,'plot_comparison')
 modes=study.plot_comparison.modes;names=study.plot_comparison.labels;
 colors=study.plot_comparison.colors;styles=study.plot_comparison.styles;
end
if nargin>=3
 [found,selection]=ismember(selected_modes,modes);
 assert(all(found),'Selected plot modes are not present in this study.');
 modes=modes(selection);names=names(selection);
 colors=colors(selection,:);styles=styles(selection);
 if numel(modes)==1,styles={'-'};end
end
for k=1:numel(modes)
 run=study.runs.(modes{k});X=run.X;t=run.t;
 for j=1:12
  values=X(:,j);if ismember(j,[6 7 8 10]),values=rad2deg(values);end
  plot(ax(j),t,values,styles{k},'Color',colors(k,:),'LineWidth',1.4,'DisplayName',names{k});
 end
 rod_kind='fixed';
 if isfield(study.config,'rod_reference'),rod_kind=study.config.rod_reference;end
 if isfield(run,'rod_reference_kind'),rod_kind=run.rod_reference_kind;end
 if (strcmp(rod_kind,'state')||isfield(run,'rod_reference_kind'))&&isfield(run,'reference_rod')
  reference_name='Current equilibrium rod reference';
  if isfield(run,'rod_reference_kind'),reference_name=[names{k} ': r_{des}'];end
  plot(ax(9),t,run.reference_rod,':','Color',colors(k,:),'LineWidth',1.1,'DisplayName',reference_name);
 end
 speed=d.p.R*(X(:,2)-X(:,3).*tan(X(:,7)));
 if strcmp(study.config.plant,'linear'),speed=d.p.R*X(:,2);end
 extra={run.U(:,1),run.U(:,2),speed,X(:,3)+d.kappa*X(:,7)-d.C0};
 for j=1:4
  plot(ax(12+j),t,extra{j},styles{k},'Color',colors(k,:),'LineWidth',1.4,'DisplayName',names{k});
 end
end
if ~study.config.include_intersection||is_sliding
 for k=1:numel(d.idx)
  j=d.idx(k);ref=d.ye(k);if j==7,ref=rad2deg(ref);end
  if j==9&&isfield(study.config,'rod_reference')&&strcmp(study.config.rod_reference,'state'),continue;end
  yline(ax(j),ref,'k:','HandleVisibility','off');
 end
end
yline(ax(15),d.speed,'k:','HandleVisibility','off');
yline(ax(16),0,'k:','HandleVisibility','off');
legend(ax(1),'Location','best','FontSize',8);
if isfield(study,'plot_comparison')&&isfield(study.runs.(modes{1}),'rod_reference_kind')
 legend(ax(9),'Location','best','FontSize',7);
end
if isfield(study.config,'equilibrium_model')&&~study.config.include_intersection&&strcmp(study.config.comparison,'feedforward')
 heading=sprintf('%s equilibrium FF | rod reference: %s',study.config.equilibrium_model,study.config.rod_reference);
end
if isfield(study,'plot_comparison'),heading=study.plot_comparison.heading;end
title(tl,sprintf('%s | %s plant | v=%.2f m/s',heading,study.config.plant,d.speed));
end
