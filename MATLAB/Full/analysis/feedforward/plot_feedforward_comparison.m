function fig = plot_feedforward_comparison(study,visible,selected_modes)
%PLOT_FEEDFORWARD_COMPARISON One figure, optional equilibrium-intersection mode.
if visible,vis='on';else,vis='off';end
d=study.design;
is_sliding=isfield(study.config,'controller_kind')&&strcmp(study.config.controller_kind,'sliding');
colors=[.85 .15 .1;.05 .3 .85;.65 .1 .75];
modes={'fixed','state'};labels={'Fixed-equilibrium FF','Current-state FF'};
if strcmp(study.config.comparison,'reduced_eigenline')
 modes={'eigenline','fixed'};labels={'Affine eigenline LQR','Reduced balancing LQR'};
end
if study.config.include_intersection
 modes={'intersection'};labels={'Equilibrium-sheet controller'};colors=[.65 .1 .75];
end
if is_sliding,labels={'Direct intersection feedback'};end
styles=repmat({'-'},1,numel(modes));
if isfield(study,'plot_comparison')
 modes=study.plot_comparison.modes;labels=study.plot_comparison.labels;
 colors=study.plot_comparison.colors;styles=study.plot_comparison.styles;
end
if nargin>=3
 [found,selection]=ismember(selected_modes,modes);
 assert(all(found),'Selected plot modes are not present in this study.');
 modes=modes(selection);labels=labels(selection);colors=colors(selection,:);styles=styles(selection);
end
for k=1:numel(modes)
 run=study.runs.(modes{k});
 if isfield(run,'event_time')&&~isempty(run.event_time)
  labels{k}=sprintf('%s (stopped at %.3g s)',labels{k},run.t(end));
 end
end
fig=figure('Name','Fixed versus current-state feedforward','Color','w', ...
 'Visible',vis,'Position',[60 60 1500 900]);
layout=tiledlayout(fig,2,2,'TileSpacing','compact');
heading='Same target and feedback gains';
if strcmp(study.config.comparison,'reduced_eigenline'),heading='Two reduced-model controllers | common target';end
if study.config.include_intersection,heading='Equilibrium-sheet feedback | original intersection shown in teal';end
if is_sliding
 heading=sprintf('Continuous feedback | normal gain %.3g, point gain %.3g', ...
  study.config.normal_gain,study.config.tangent_gain*study.config.position_enable);
end
if isfield(study.config,'equilibrium_model')&&strcmp(study.config.comparison,'feedforward')&&~study.config.include_intersection
 heading=sprintf('%s equilibrium FF | rod reference: %s',study.config.equilibrium_model,study.config.rod_reference);
end
if isfield(study,'plot_comparison'),heading=study.plot_comparison.heading;end
title(layout,sprintf('%s | speed %.2f m/s | %s model',heading,d.speed,study.config.plant));
X=[];for k=1:numel(modes),X=[X;study.runs.(modes{k}).X];end %#ok<AGROW>
ref=d.ye;
if study.config.include_intersection&&~is_sliding,ref=X(1,d.idx)';end
lo=min([rad2deg(X(:,7));rad2deg(ref(4))]);hi=max([rad2deg(X(:,7));rad2deg(ref(4))]);
pad=max(.5,.15*(hi-lo));tl=[lo-pad hi+pad];tl=max(-85,min(85,tl));
lo=min([X(:,3);ref(5)]);hi=max([X(:,3);ref(5)]);pad=max(.03,.15*(hi-lo));sl=[lo-pad hi+pad];
lo=min([X(:,9);ref(3)]);hi=max([X(:,9);ref(3)]);pad=max(.005,.15*(hi-lo));rl=[lo-pad hi+pad];
for panel=1:2
 ax=nexttile(layout);hold(ax,'on');grid(ax,'on');
 if panel==1,tlim=[-45 45];slim=[-3 3];rlim=[-1 1];else,tlim=tl;slim=sl;rlim=rl;end
 [th,s3]=meshgrid(deg2rad(linspace(tlim(1),tlim(2),101)),linspace(slim(1),slim(2),101));
 if strcmp(study.config.plant,'full')
  rr=eigenline_reference(th,s3./cos(th),d);
 else
  rr=(d.GT*th+d.H*d.V*s3)/(d.p.g*d.p.mr);
 end
 surf(ax,rad2deg(th),s3,rr,'FaceColor',[.25 .65 .9],'FaceAlpha',.2,'EdgeColor','none','DisplayName','Equilibrium surface');
 [tp,rp]=meshgrid(deg2rad(linspace(tlim(1),tlim(2),2)),rlim);
 surf(ax,rad2deg(tp),d.C0-d.kappa*tp,rp,'FaceColor',[1 .65 .25],'FaceAlpha',.18,'EdgeColor','none','DisplayName','Linear invariant');
 if study.config.include_intersection
  tc=deg2rad(linspace(tlim(1),tlim(2),1201));sc=d.C0-d.kappa*tc;
  if strcmp(study.config.plant,'full'),rc=eigenline_reference(tc,sc./cos(tc),d);
  else,rc=(d.GT*tc+d.H*d.V*sc)/(d.p.g*d.p.mr);end
  plot3(ax,rad2deg(tc),sc,rc,'Color',[0 .45 .4],'LineWidth',2.5,'DisplayName','Blue / yellow intersection');
 end
 if strcmp(study.config.comparison,'reduced_eigenline')
  alpha=linspace(-5,5,1001);line=d.ye+d.v0*alpha;
  plot3(ax,rad2deg(line(4,:)),line(5,:),line(3,:),'k--','DisplayName','Shifted eigenline through target');
 end
 for k=1:numel(modes)
  run=study.runs.(modes{k});
  plot3(ax,rad2deg(run.X(:,7)),run.X(:,3),run.X(:,9),'Color',colors(k,:),'LineStyle',styles{k},'LineWidth',2,'DisplayName',labels{k});
 end
 plot3(ax,rad2deg(X(1,7)),X(1,3),X(1,9),'ko','MarkerFaceColor','k','DisplayName','Initial state');
 if is_sliding
  plot3(ax,rad2deg(d.theta_e),d.ye(5),d.r_e,'kd','MarkerFaceColor','y','MarkerSize',8,'DisplayName','Selected point on intersection');
 elseif ~study.config.include_intersection
  plot3(ax,rad2deg(d.theta_e),d.omega_e,d.r_e,'kd','MarkerFaceColor','y','MarkerSize',8,'DisplayName','Target equilibrium');
 end
 for k=1:numel(modes)
  run=study.runs.(modes{k});
  plot3(ax,rad2deg(run.X(end,7)),run.X(end,3),run.X(end,9),'p','Color',colors(k,:),'MarkerFaceColor',colors(k,:),'MarkerSize',10,'HandleVisibility','off');
 end
 xlim(ax,tlim);ylim(ax,slim);zlim(ax,rlim);view(ax,[-40 22]);
 xlabel(ax,'\theta (deg)');ylabel(ax,'\sigma_3 (rad/s)');zlabel(ax,'r (m)');
 if panel==1
  title(ax,'Wide state-space view');legend(ax,'Location','best','FontSize',8);
 elseif study.config.include_intersection
  drift=X(end,3)+d.kappa*X(end,7)-d.C0;
  title(ax,sprintf('Local view | final plane residual %.4g rad/s',drift));
 else
  title(ax,'Local state-space view');
 end
end
ax=nexttile(layout);hold(ax,'on');grid(ax,'on');
for k=1:numel(modes)
 run=study.runs.(modes{k});
 plot(ax,rad2deg(run.X(:,7)),run.X(:,3),'Color',colors(k,:),'LineStyle',styles{k},'LineWidth',2,'DisplayName',labels{k});
 plot(ax,rad2deg(run.X(end,7)),run.X(end,3),'p','Color',colors(k,:),'MarkerFaceColor',colors(k,:),'MarkerSize',10,'HandleVisibility','off');
end
th=deg2rad(linspace(tl(1),tl(2),100));
plot(ax,rad2deg(th),d.C0-d.kappa*th,'--','Color',[.95 .5 .05],'DisplayName','Linear invariant');
if strcmp(study.config.comparison,'reduced_eigenline')
 plot(ax,rad2deg(th),d.omega_e+(th-d.theta_e)/d.v0(4),'k--','DisplayName','Shifted eigenline');
end
if is_sliding
 plot(ax,rad2deg(d.theta_e),d.ye(5),'kd','MarkerFaceColor','y','DisplayName','Selected point');
elseif ~study.config.include_intersection
 plot(ax,rad2deg(d.theta_e),d.omega_e,'kd','MarkerFaceColor','y','DisplayName','Target equilibrium');
end
xlabel(ax,'\theta (deg)');ylabel(ax,'\sigma_3 (rad/s)');title(ax,'Lean-yaw projection');legend(ax,'Location','best');
ax=nexttile(layout);hold(ax,'on');grid(ax,'on');
if study.config.include_intersection
 run=study.runs.intersection;X=run.X;
 if strcmp(study.config.plant,'full'),rref=eigenline_reference(X(:,7),X(:,3)./cos(X(:,7)),d);
 else,rref=(d.GT*X(:,7)+d.H*d.V*X(:,3))/(d.p.g*d.p.mr);end
 yyaxis(ax,'left');
 plot(ax,run.t,1000*(X(:,9)-rref),'Color',[0 .45 .4],'LineWidth',1.6,'DisplayName','Blue surface residual');
 ylabel(ax,'r - r_{eq} (mm)');
 yyaxis(ax,'right');
 plot(ax,run.t,X(:,3)+d.kappa*X(:,7)-d.C0,'--','Color',[.9 .45 0],'LineWidth',1.6,'DisplayName','Original yellow plane residual');
 ylabel(ax,'\sigma_3 + \kappa\theta - C_0 (rad/s)');
 yline(ax,0,'k:','HandleVisibility','off');
 xlabel(ax,'t (s)');title(ax,'Residuals of the two intersection constraints');
else
 for k=1:numel(modes)
  run=study.runs.(modes{k});
  plot(ax,run.t,run.U(:,1),'Color',colors(k,:),'LineStyle',styles{k},'LineWidth',1.6,'DisplayName',[labels{k} ': total']);
  plot(ax,run.t,run.feedforward(:,1),'--','Color',colors(k,:),'DisplayName',[labels{k} ': FF']);
 end
 xlim(ax,[0 min(8,study.config.duration)]);
 xlabel(ax,'t (s)');ylabel(ax,'Force (N)');title(ax,'Applied force and feedforward');
end
legend(ax,'Location','best');
end
