function figures = plot_eigenline_manifold(report,show_figures,comparison)
%PLOT_EIGENLINE_MANIFOLD Full states, geometry, and transverse feedback errors.
if nargin<2, show_figures=true; end
if nargin<3, comparison=[]; end
trajectory_name='Full-model trajectory';
if ~isempty(comparison), trajectory_name='Eigenline controller trajectory'; end
visibility='off'; if show_figures, visibility='on'; end
t=report.t; X=report.X; d=report.design; g=report.geometry;
figures=gobjects(1,3);
figures(1)=figure('Name','Eigenline controller: full-model states', ...
    'Visible',visibility,'Color','w','Position',[40 40 1550 1050]);
tl=tiledlayout(figures(1),4,4,'TileSpacing','compact','Padding','compact');
labels={'\sigma_1 (rad/s)','\sigma_2 (rad/s)','\sigma_3 (rad/s)', ...
    '\sigma_r (m/s)','\sigma_g (rad/s)','\psi (deg)','\theta (deg)', ...
    '\phi (deg)','r (m)','\gamma (deg)','x_G (m)','y_G (m)'};
for j=1:12
    ax=nexttile(tl); values=X(:,j);
    if ismember(j,[6 7 8 10]), values=rad2deg(values); end
    plot(ax,t,values,'b','LineWidth',1.3,'DisplayName','Full nonlinear model'); hold(ax,'on');
    k=find(d.idx==j,1);
    if ~isempty(k) && j~=3
        target=report.line_projection(:,k);
        if j==7, target=rad2deg(target); end
        plot(ax,t,target,'k--','LineWidth',1,'DisplayName','Line at current sigma_3');
    end
    grid(ax,'on'); xlabel(ax,'t (s)'); ylabel(ax,labels{j});
    if j==7, legend(ax,'Location','best','FontSize',7); end
end
for j=1:2
    ax=nexttile(tl); hold(ax,'on');
    plot(ax,t,report.U(:,j),'b','LineWidth',1.2,'DisplayName','Applied');
    plot(ax,t,report.feedforward(:,j),'--','LineWidth',1,'DisplayName','Feedforward');
    plot(ax,t,report.raw_input(:,j),':','LineWidth',1,'DisplayName','Requested');
    xlabel(ax,'t (s)'); labs={'F (N)','M_2 (N m)'}; ylabel(ax,labs{j}); grid(ax,'on');
    legend(ax,'Location','best','FontSize',7);
end
ax=nexttile(tl);
plot(ax,t,d.p.R*(X(:,2)-X(:,3).*tan(X(:,7))),'LineWidth',1.3); hold(ax,'on');
yline(ax,d.speed,'k--'); xlabel(ax,'t (s)'); ylabel(ax,'R d\phi/dt (m/s)'); grid(ax,'on');
ax=nexttile(tl); plot(ax,X(:,11),X(:,12),'LineWidth',1.3);
xlabel(ax,'x_G (m)'); ylabel(ax,'y_G (m)'); axis(ax,'equal'); grid(ax,'on');
title(tl,sprintf('Full 12-state plant | eigenline feedback | v=%.3g m/s, initial lean=%.3g deg', ...
    d.speed,rad2deg(X(1,7))));

figures(2)=figure('Name','Equilibrium manifold, eigenvector and trajectory', ...
    'Visible',visibility,'Color','w','Position',[70 40 1500 1050]);
tl=tiledlayout(figures(2),2,2,'TileSpacing','compact','Padding','compact');
k=d.w(4);
invariant0=X(1,d.idx)*d.w;
predicted=(invariant0/(d.w'*d.v0))*d.v0;
for panel=1:2
    ax=nexttile(tl); hold(ax,'on');
    if panel==1
        sheet=g.surface;
    else
        % Resample the local domain so the zoom retains surface detail.
        xr=rad2deg([X(:,7);0]); yr=[X(:,3);0]; zr=[X(:,9);0];
        if ~isempty(comparison)
            xr=[xr;rad2deg(comparison.X(:,7))];
            yr=[yr;comparison.X(:,3)];zr=[zr;comparison.X(:,9)];
        end
        mx=max(.3,.12*(max(xr)-min(xr))); my=max(.025,.12*(max(yr)-min(yr))); mz=max(.003,.12*(max(zr)-min(zr)));
        local_x=[min(xr)-mx max(xr)+mx]; local_y=[min(yr)-my max(yr)+my];
        local_z=[min(zr)-mz max(zr)+mz];
        [theta,sigma3]=meshgrid(deg2rad(linspace(local_x(1),local_x(2),101)), ...
            linspace(local_y(1),local_y(2),101));
        r=eigenline_reference(theta,sigma3./cos(theta),d);
        sheet=struct('theta',theta,'sigma3',sigma3,'r',r);
    end
    surf(ax,rad2deg(sheet.theta),sheet.sigma3,sheet.r, ...
        'FaceColor',[.25 .65 .85],'FaceAlpha',.22,'EdgeColor','none', ...
        'DisplayName','Exact input-supported equilibrium sheet');
    if panel==1
        bounds_x=g.overview_limits.theta_deg;
        bounds_y=g.overview_limits.sigma3; bounds_z=g.overview_limits.r;
    else
        bounds_x=local_x; bounds_y=local_y; bounds_z=local_z;
    end
    if panel==1
        zero_force=g.zero_force_surface;
    else
        zero_force=eigenline_zero_force_surface(d,bounds_x,bounds_y,bounds_z);
    end
    surf(ax,rad2deg(zero_force.theta),zero_force.sigma3,zero_force.r, ...
        'FaceColor',[.15 .75 .25],'FaceAlpha',.25,'EdgeColor','none', ...
        'DisplayName','F_e = 0 surface (before equilibrium constraint)');
    % Linear invariant level set through the initial condition, independent
    % of rod position. Clip its lean interval to the displayed yaw bounds.
    invariant_theta=sort((invariant0-bounds_y)/k);
    invariant_theta=[max(deg2rad(bounds_x(1)),invariant_theta(1)), ...
        min(deg2rad(bounds_x(2)),invariant_theta(2))];
    if invariant_theta(1)<invariant_theta(2)
        [th,rr]=meshgrid(invariant_theta,bounds_z);
        surf(ax,rad2deg(th),invariant0-k*th,rr, ...
            'FaceColor',[1 .55 .1],'FaceAlpha',.18,'EdgeColor','none', ...
            'DisplayName','Linear invariant: sigma_3 + k theta = C_0');
        th=linspace(invariant_theta(1),invariant_theta(2),201);
        s3=invariant0-k*th;
        rr=eigenline_reference(th,s3./cos(th),d);
        plot3(ax,rad2deg(th),s3,rr,'Color',[0 .4 .55], ...
            'LineWidth',2,'LineStyle','-', ...
            'DisplayName','Invariant plane / equilibrium sheet intersection');
    end
    c=g.free_equilibrium_curve; l=g.line;
    plot3(ax,rad2deg(c(:,4)),c(:,5),c(:,3),'Color',[.1 .6 .2], ...
        'LineWidth',2.5,'DisplayName','Exact F=0 equilibrium curve');
    plot3(ax,rad2deg(l(:,4)),l(:,5),l(:,3),'k--','LineWidth',2, ...
        'DisplayName','Supplied eigenline: alpha v_0');
    quiver3(ax,0,0,0,rad2deg(d.v0(4)*.15),.15,d.v0(3)*.15,0, ...
        'Color',[.65 .1 .65],'LineWidth',2,'MaxHeadSize',.6,'DisplayName','v_0 direction');
    plot3(ax,rad2deg(X(:,7)),X(:,3),X(:,9),'r','LineWidth',1.7, ...
        'DisplayName',trajectory_name);
    plot3(ax,rad2deg(X(1,7)),X(1,3),X(1,9),'bo','MarkerFaceColor','b', ...
        'DisplayName','Initial state');
    plot3(ax,rad2deg(X(end,7)),X(end,3),X(end,9),'rp','MarkerFaceColor','r', ...
        'MarkerSize',11,'DisplayName','Final state');
    if ~isempty(comparison)
        Y=comparison.X;
        plot3(ax,rad2deg(Y(:,7)),Y(:,3),Y(:,9),'Color',[0 .25 .9], ...
            'LineWidth',2,'DisplayName','Overleaf full-model LQR trajectory');
        plot3(ax,rad2deg(Y(end,7)),Y(end,3),Y(end,9),'s', ...
            'Color',[0 .25 .9],'MarkerFaceColor',[0 .25 .9], ...
            'MarkerSize',7,'DisplayName','Overleaf LQR final state');
        if isfield(comparison,'target_state')
            target=comparison.target_state;
            plot3(ax,rad2deg(target(7)),target(3),target(9),'d', ...
                'Color',[0 .1 .6],'MarkerFaceColor','w','MarkerSize',10, ...
                'LineWidth',1.5,'DisplayName','Overleaf selected target');
            if strcmp(comparison.target_mode,'upright')
                s3=linspace(bounds_y(1),bounds_y(2),201);
                rr=eigenline_reference(zeros(size(s3)),s3,d);
                plot3(ax,zeros(size(s3)),s3,rr,'--','Color',[0 .25 .9], ...
                    'LineWidth',1.4,'DisplayName','Overleaf target set: theta = 0');
            end
        end
    end
    plot3(ax,rad2deg(predicted(4)),predicted(5),predicted(3),'d', ...
        'Color',[.85 .4 0],'MarkerFaceColor',[1 .65 .1],'MarkerSize',7, ...
        'DisplayName','Invariant / eigenline intersection (linear prediction)');
    ids=unique(round(linspace(1,numel(t),9)));
    for j=ids
        q=report.line_projection(j,:);
        plot3(ax,rad2deg([X(j,7) q(4)]),[X(j,3) q(5)],[X(j,9) q(3)], ...
            ':','Color',[.5 .5 .5],'HandleVisibility','off');
    end
    xlabel(ax,'\theta (deg)'); ylabel(ax,'\sigma_3 (rad/s)'); zlabel(ax,'r (m)');
    grid(ax,'on'); box(ax,'on'); view(ax,[-45 24]);
    if panel==1
        xlim(ax,g.overview_limits.theta_deg);
        ylim(ax,g.overview_limits.sigma3); zlim(ax,g.overview_limits.r);
        xticks(ax,-45:15:45); yticks(ax,-3:1:3); zticks(ax,-1:.5:1);
        title(ax,'Wide manifold view: -45 to +45 deg, r = +/-1 m, sigma_3 = +/-3 rad/s');
        legend(ax,'Location','best','FontSize',7);
    else
        title(ax,'Local manifold, linear invariant and trajectory');
        if ~isempty(comparison)
            title(ax,'Local state-space comparison: eigenline (red), Overleaf LQR (blue)');
        end
        xlim(ax,local_x); ylim(ax,local_y); zlim(ax,local_z);
    end
end
ax=nexttile(tl); hold(ax,'on');
plot(ax,rad2deg(c(:,4)),c(:,5),'Color',[.1 .6 .2],'LineWidth',2,'DisplayName','Exact F=0 curve');
plot(ax,rad2deg(l(:,4)),l(:,5),'k--','LineWidth',1.5, ...
    'DisplayName','Projection of span(v_0)');
quiver(ax,0,0,rad2deg(d.v0(4)),d.v0(5),0, ...
    'Color',[.65 .1 .65],'LineWidth',2.5,'MaxHeadSize',.5, ...
    'DisplayName','v_0 projection');
sigma_range=linspace(min(l(:,5)),max(l(:,5)),301);
plot(ax,rad2deg((invariant0-sigma_range)/k),sigma_range, ...
    'Color',[.85 .4 0],'LineWidth',1.5,'LineStyle','-.', ...
    'DisplayName','Linear invariant: sigma_3 + k theta = C_0');
plot(ax,rad2deg(X(:,7)),X(:,3),'r','LineWidth',1.3,'DisplayName',trajectory_name);
plot(ax,rad2deg(X(end,7)),X(end,3),'rp','MarkerFaceColor','r','MarkerSize',10,'HandleVisibility','off');
if ~isempty(comparison)
    Y=comparison.X;
    plot(ax,rad2deg(Y(:,7)),Y(:,3),'Color',[0 .25 .9],'LineWidth',1.6, ...
        'DisplayName','Overleaf full-model LQR trajectory');
    plot(ax,rad2deg(Y(end,7)),Y(end,3),'s','Color',[0 .25 .9], ...
        'MarkerFaceColor',[0 .25 .9],'MarkerSize',6,'HandleVisibility','off');
    if isfield(comparison,'target_state')
        target=comparison.target_state;
        plot(ax,rad2deg(target(7)),target(3),'d','Color',[0 .1 .6], ...
            'MarkerFaceColor','w','MarkerSize',8,'LineWidth',1.4, ...
            'DisplayName','Overleaf selected target');
        if strcmp(comparison.target_mode,'upright')
            xline(ax,0,'--','Color',[0 .25 .9],'LineWidth',1.2, ...
                'DisplayName','Overleaf target set: theta = 0');
        end
    end
end
xlabel(ax,'\theta (deg)'); ylabel(ax,'\sigma_3 (rad/s)'); grid(ax,'on');
title(ax,sprintf('Lean-yaw projection | k=%.4g, C_0=%.4g',k,invariant0));
legend(ax,'Location','best','FontSize',8);
ax=nexttile(tl);
yyaxis(ax,'left');
plot(ax,c(:,5),1e3*(c(:,3)-d.v0(3)*c(:,5)),'LineWidth',1.6);
ylabel(ax,'r_{curve} - c_r \sigma_3 (mm)');
yyaxis(ax,'right');
plot(ax,c(:,5),rad2deg(c(:,4)-d.v0(4)*c(:,5)),'--','LineWidth',1.6);
ylabel(ax,'\theta_{curve} - c_\theta \sigma_3 (deg)');
xlabel(ax,'\sigma_3 (rad/s)'); grid(ax,'on');
title(ax,'Deviation of the exact equilibrium curve from its tangent line');
title(tl,'v_0 is tangent at straight rolling; the eigenline is a local approximation');

figures(3)=figure('Name','Eigenline transverse errors', ...
    'Visible',visibility,'Color','w','Position',[90 80 1350 850]);
tl=tiledlayout(figures(3),3,2,'TileSpacing','compact','Padding','compact');
labs={'e_1 = \sigma_1 (rad/s)','e_2 = \sigma_r (m/s)', ...
    'e_3 = r - v_{0,3}\sigma_3 (m)','e_4 = \theta - v_{0,4}\sigma_3 (deg)'};
for j=1:4
    ax=nexttile(tl); z=report.error(:,j); if j==4, z=rad2deg(z); end
    plot(ax,t,z,'LineWidth',1.3); grid(ax,'on'); yline(ax,0,'k:');
    xlabel(ax,'t (s)'); ylabel(ax,labs{j});
end
ax=nexttile(tl); distance=vecnorm(X(:,d.idx)-report.nearest_line_projection,2,2);
semilogy(ax,t,max(vecnorm(report.error,2,2),1e-14),'LineWidth',1.3); hold(ax,'on');
semilogy(ax,t,max(distance,1e-14),'--','LineWidth',1.2); grid(ax,'on');
xlabel(ax,'t (s)'); ylabel(ax,'Norm in stated SI coordinates');
legend(ax,{'Feedback |z|','Euclidean distance to line'},'Location','best');
ax=nexttile(tl); invariant=X(:,d.idx)*d.w;
plot(ax,t,invariant,'LineWidth',1.3); hold(ax,'on'); yline(ax,invariant(1),'k--');
grid(ax,'on'); xlabel(ax,'t (s)'); ylabel(ax,'w^T y');
title(ax,'Linear invariant; nonlinear drift is retained');
title(tl,'Feedback error to span(v_0); all nonlinear states remain integrated');
end
