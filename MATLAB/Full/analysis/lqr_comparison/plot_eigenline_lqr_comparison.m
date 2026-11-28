function figures = plot_eigenline_lqr_comparison(study,show_figures)
% Both controllers share every axis; one window per physical/initial case.
visibility='off';if show_figures,visibility='on';end
figures=gobjects(1,numel(study.cases));
colors=[0 .35 .8;.85 .2 .1];names={'Eigenline LQR','Overleaf full-model LQR'};
for j=1:numel(study.cases)
 c=study.cases{j};full=c.full_design;p=c.eigenline.design.p;
 figures(j)=figure('Visible',visibility,'Color','w','Position',[40 40 1550 1050], ...
  'Name',sprintf('Controller comparison: %s, BR=%g',c.scenario,c.damping));
 tl=tiledlayout(figures(j),3,3,'TileSpacing','compact','Padding','compact');
 ax=gobjects(1,9);for a=1:9,ax(a)=nexttile(tl);hold(ax(a),'on');grid(ax(a),'on');end
 methods={'eigenline','full_lqr'};
 for method=1:2
  r=c.(methods{method});X=r.X;t=r.t;
  speed=p.R*(X(:,2)-X(:,3).*tan(X(:,7)));yaw=X(:,3)./cos(X(:,7));
  phase=X(:,6)-full.xe(6)-full.omega*t;
  phase=atan2(sin(phase),cos(phase));
  vals={rad2deg(X(:,7)),100*X(:,9),yaw,r.U(:,1),r.U(:,2),speed,rad2deg(X(:,10)),rad2deg(phase)};
  for a=1:8
   plot(ax(a),t,vals{a},'Color',colors(method,:),'LineWidth',1.6,'DisplayName',names{method});
  end
  plot3(ax(9),rad2deg(X(:,7)),X(:,3),X(:,9),'Color',colors(method,:), ...
   'LineWidth',1.7,'DisplayName',names{method});
  plot3(ax(9),rad2deg(X(end,7)),X(end,3),X(end,9),'o','Color',colors(method,:), ...
   'MarkerFaceColor',colors(method,:),'HandleVisibility','off');
 end
 labels={'Lean theta (deg)','Rod r (cm)','Yaw rate (rad/s)','Rod force F (N)', ...
  'Drive torque M_2 (N m)','R dphi/dt (m/s)','Body gamma (deg)','Heading phase error (deg)'};
 targets=[rad2deg(full.xe(7)),100*full.xe(9),full.omega,full.ue',study.config.speed,0,0];
 for a=1:8
  xlabel(ax(a),'Time (s)');ylabel(ax(a),labels{a});
  yline(ax(a),targets(a),'k--','HandleVisibility','off');
 end
 legend(ax(1),'Location','best','FontSize',8);
 % Annotate limits without expanding the axes enough to hide small inputs.
 title(ax(4),'Common force limit: +/-27.5 N');
 title(ax(5),'Common torque limit: +/-15 N m');
 plot3(ax(9),rad2deg(full.xe(7)),full.xe(3),full.xe(9),'kp','MarkerFaceColor','k', ...
  'MarkerSize',11,'DisplayName','Overleaf selected equilibrium reference');
 x0=c.eigenline.initial_state;
 plot3(ax(9),rad2deg(x0(7)),x0(3),x0(9),'ks','MarkerFaceColor','w','MarkerSize',8, ...
  'DisplayName','Common initial state');
 xlabel(ax(9),'theta (deg)');ylabel(ax(9),'sigma_3 (rad/s)');zlabel(ax(9),'r (m)');
 view(ax(9),[-45 24]);legend(ax(9),'Location','best','FontSize',7);
 title(tl,sprintf(['Same full nonlinear plant, initial state and limits | v=%.3g m/s, B_R=%g | %s\n' ...
  'Blue: eigenline-error LQR; red: full-model SVD LQR; original cost weights retained'], ...
  study.config.speed,c.damping,strrep(c.scenario,'_',' ')));
end
end
