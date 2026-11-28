function fig = plot_approximate_invariant(study,visible)
% Forward/backward trajectories with Eq.12.10 surface replacing yellow plane.
d=study.design;p=d.p;c=p.JPz+p.JR+p.JW2;
backward=study.runs.backward;
backward_only=isfield(study,'plot_backward_only')&&study.plot_backward_only;
if ~backward_only,forward=study.runs.forward;end
initial=approximate_invariant(study.initial_state',d);H0=initial.H;
vis='off';if visible,vis='on';end
fig=figure('Visible',vis,'Color','w','Position',[60 60 1500 930], ...
 'Name',sprintf('Approximate invariant + backward time: IC %.4g deg',rad2deg(study.initial_state(7))));
tl=tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
if backward_only
 title(tl,sprintf('IC %.4g deg | backward closed loop: integrate from t=0 toward t<0 | Eq.12.10', ...
     rad2deg(study.initial_state(7))));
 allX=backward.X;colors=[.85 .15 .1];names={'Backward time'};runs={backward};
else
 title(tl,sprintf('IC %.4g deg | Eq.12.10 candidate surface | same closed loop in both time directions', ...
     rad2deg(study.initial_state(7))));
 allX=[forward.X;backward.X];colors=[.05 .3 .85;.85 .15 .1];
 names={'Forward time','Backward time'};runs={forward,backward};
end
for panel=1:2
 ax=nexttile(tl);hold(ax,'on');grid(ax,'on');
 if panel==1
     thlim=[-45 45];slim=[-3 3];rlim=[-1 1];
 else
     thlim=limits(rad2deg(allX(:,7)),1);thlim=max(-89.5,min(89.5,thlim));
     slim=limits(allX(:,3),.05);rlim=limits(allX(:,9),.02);
 end
 [th,s3]=meshgrid(deg2rad(linspace(thlim(1),thlim(2),121)),linspace(slim(1),slim(2),121));
 % Plot only the real branch of the blue equilibrium sheet.
 om=s3./cos(th);aa=p.mr*om.^2.*sin(th).*cos(th);
 bb=p.g*p.mr*cos(th)-d.V*p.R*p.mr*om.*sin(th)+p.R*p.mr*om.^2.*cos(2*th);
 dd=-d.GT*sin(th)-d.V*d.H*om.*cos(th)+d.KT*om.^2.*sin(th).*cos(th);
 disc=bb.^2-4*aa.*dd;rr=nan(size(th));ok=disc>=0;
 denominator=bb(ok)+sqrt(disc(ok));rr(ok)=-2*dd(ok)./denominator;
 surf(ax,rad2deg(th),s3,rr,'FaceColor',[.25 .65 .9],'FaceAlpha',.2, ...
     'EdgeColor','none','DisplayName','Equilibrium surface');
 [th,rod]=meshgrid(deg2rad(linspace(thlim(1),thlim(2),161)),linspace(rlim(1),rlim(2),161));
 D=(c+p.mr*rod.^2).*cos(th)-p.R*p.mr*rod.*sin(th);
 s3=(H0-p.JW1*d.V*sin(th))./D;
 s3(abs(D)<1e-7*c|s3<slim(1)|s3>slim(2))=NaN;
 surf(ax,rad2deg(th),s3,rod,'FaceColor',[1 .65 .25],'FaceAlpha',.23, ...
     'EdgeColor','none','DisplayName','Eq.12.10 approximate invariant surface');
 for k=1:numel(runs)
     q=runs{k};label=sprintf('%s: t=%.4g s (%s)',names{k},q.t(end),q.stop_reason);
     plot3(ax,rad2deg(q.X(:,7)),q.X(:,3),q.X(:,9),'Color',colors(k,:), ...
         'LineWidth',2,'DisplayName',label);
     plot3(ax,rad2deg(q.X(end,7)),q.X(end,3),q.X(end,9),'p', ...
         'Color',colors(k,:),'MarkerFaceColor',colors(k,:),'MarkerSize',10,'HandleVisibility','off');
 end
 x0=study.initial_state;
 plot3(ax,rad2deg(x0(7)),x0(3),x0(9),'ko','MarkerFaceColor','k','DisplayName','Common initial state (t=0)');
 xlim(ax,thlim);ylim(ax,slim);zlim(ax,rlim);view(ax,[-40 22]);
 xlabel(ax,'\theta (deg)');ylabel(ax,'\sigma_3 (rad/s)');zlabel(ax,'r (m)');
 if panel==1,title(ax,'Wide view');legend(ax,'Location','best','FontSize',8);
 elseif backward_only,title(ax,'Local view: backward trajectory');
 else,title(ax,'Local view: forward and backward branches');end
end
for k=1:numel(runs)
 ax=nexttile(tl);hold(ax,'on');grid(ax,'on');q=runs{k};
 plot(ax,q.t,q.linear_residual,'--','Color',[.45 .45 .45],'LineWidth',1.5, ...
     'DisplayName','Linear: \sigma_3+\kappa\theta-C_0');
 plot(ax,q.t,q.nonlinear_residual,'Color',colors(k,:),'LineWidth',1.6, ...
     'DisplayName','Eq.12.10: (H-H_0)/c');
 yline(ax,0,'k:','HandleVisibility','off');xlabel(ax,'Physical time t (s)');
 ylabel(ax,'Normalized level-set residual (rad/s)');
 title(ax,sprintf('%s | %s at t=%.4g s',names{k},q.stop_reason,q.t(end)));
 legend(ax,'Location','best','FontSize',8);
end
if backward_only
 ax=nexttile(tl);hold(ax,'on');grid(ax,'on');q=backward;
 th=q.X(:,7);r=q.X(:,9);
 D=(c+p.mr*r.^2).*cos(th)-p.R*p.mr*r.*sin(th);
 predicted=(H0-p.JW1*d.V*sin(th))./D;
 predicted(abs(D)<1e-7*c)=NaN;
 plot(ax,rad2deg(th),q.X(:,3),'Color',colors(1,:),'LineWidth',1.8,'DisplayName','Backward trajectory');
 plot(ax,rad2deg(th),predicted,'--','Color',[.95 .55 .1],'LineWidth',1.4, ...
     'DisplayName','Eq.12.10 evaluated along r(t)');
 plot(ax,rad2deg(th(1)),q.X(1,3),'ko','MarkerFaceColor','k','DisplayName','Initial state, t=0');
 xlabel(ax,'\theta (deg)');ylabel(ax,'\sigma_3 (rad/s)');title(ax,'Lean-yaw projection');
 legend(ax,'Location','best','FontSize',8);
end
end
function value=limits(x,pad)
lo=min(x);hi=max(x);extra=max(pad,.1*(hi-lo));value=[lo-extra hi+extra];
end
