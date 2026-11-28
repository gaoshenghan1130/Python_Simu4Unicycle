% Gabor's check: forward to T, then integrate from that FULL state back to 0.
% Keep all controller references/gains fixed; do NOT recompute C0 at the turn.
% Display two figures only. No files are saved.
theta_values=[4.1 4.2];
turn_time=.1;                  % Forward segment to retrace, seconds
speed=1.2;
rel_tol=1e-12;abs_tol=1e-14;max_step=.0005;
Q_error=[2 2 20 20];rho_force=.1;
full_root=fileparts(fileparts(mfilename('fullpath')));
addpath(full_root,fullfile(full_root,'config'),fullfile(full_root,'analysis','invariant_surface'));
cfg=struct('theta0_deg',0,'duration',.001,'speed',speed,'rod_stop',Inf, ...
    'force_limit',Inf,'lean_limit_deg',89,'body_limit_deg',89,'plant','full', ...
    'equilibrium_model','nonlinear','rod_reference','state', ...
    'track_rod_reference_rate',false,'theta_cubic_gain',0,'balance_gain',[], ...
    'show_figures',false,'save_figures',false,'save_data',false);
evalc('seed=run_study(''feedforward_comparison'',cfg);');
cfg=seed.config;feedback_design=balance_current_rod_design(seed.design,Q_error,rho_force,false);
opts=odeset('RelTol',rel_tol,'AbsTol',abs_tol,'MaxStep',max_step);
checks=cell(1,numel(theta_values));figures=gobjects(1,numel(theta_values));
for n=1:numel(theta_values)
    theta0=theta_values(n);x0=zeros(12,1);x0(2)=seed.design.V;x0(7)=deg2rad(theta0);
    d=seed.design;d.ell=feedback_design.gain;d.C0=d.kappa*x0(7);
    d.omega_e=d.C0;d.Omega_e=d.C0;
    [d.r_e,d.F_e]=eigenline_reference(0,d.Omega_e,d);
    d.ye=[0;0;d.r_e;0;d.omega_e];d=balance_feedforward_diagnostics(d,cfg);
    rhs=@(t,x) model_rhs(t,x,balance_feedforward_control(x,d,'state',cfg),d.p);
    % Same physical time, RHS and fixed design in both directions.
    fwd=ode45(rhs,[0 turn_time],x0,opts);
    xturn=deval(fwd,turn_time);
    back=ode45(rhs,[turn_time 0],xturn,opts);
    assert(isequal(back.y(:,1),xturn),'Backward IC must be the complete forward endpoint.');
    times=linspace(0,turn_time,1001);
    xf=deval(fwd,times);xb=deval(back,times);
    error=xb-xf;
    scaled_error=max(abs(error)./max(1,abs(xf)),[],1);
    max_error=max(abs(error),[],2);return_error=back.y(:,end)-x0;
    fprintf('IC %.1f deg | turn at %.3g s | max scaled 12-state error %.6g | max return component error %.6g\n', ...
        theta0,turn_time,max(scaled_error),max(abs(return_error)));
    fprintf('  max errors: theta %.6g deg; sigma3 %.6g rad/s; rod %.6g m\n', ...
        rad2deg(max_error(7)),max_error(3),max_error(9));
    if max(scaled_error)>1e-6
        warning('Retrace:Accuracy','Round-trip error is large; shorten turn_time or tighten solver settings.');
    end
    checks{n}=struct('theta0_deg',theta0,'design',d,'forward',fwd,'backward',back, ...
        't',times,'forward_states',xf,'backward_states',xb, ...
        'scaled_error',scaled_error,'return_error',return_error);
    fig=figure('Color','w','Position',[60 60 1300 850], ...
        'Name',sprintf('Forward/backward retracing: IC %.1f deg',theta0));
    tl=tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
    title(tl,sprintf('IC %.1f deg | forward: 0 to %.2g s | backward: %.2g to 0 s | same full-state dynamics', ...
        theta0,turn_time,turn_time));
    ax=nexttile(tl);hold(ax,'on');grid(ax,'on');
    plot3(ax,rad2deg(xf(7,:)),xf(3,:),xf(9,:),'b-','LineWidth',2.5,'DisplayName','Forward');
    plot3(ax,rad2deg(xb(7,:)),xb(3,:),xb(9,:),'r--','LineWidth',1.5,'DisplayName','Backward retrace');
    plot3(ax,rad2deg(x0(7)),x0(3),x0(9),'ko','MarkerFaceColor','k','DisplayName','Original IC');
    plot3(ax,rad2deg(xturn(7)),xturn(3),xturn(9),'kd','MarkerFaceColor','y','DisplayName','Turnaround');
    xlabel(ax,'\theta (deg)');ylabel(ax,'\sigma_3 (rad/s)');zlabel(ax,'r (m)');
    title(ax,'Same trajectory segment, opposite integration directions');view(ax,[-40 22]);legend(ax,'Location','best');
    indices=[7 9];labels={'\theta (deg)','r (m)'};
    for j=1:2
        ax=nexttile(tl);hold(ax,'on');grid(ax,'on');
        scale=1;if indices(j)==7,scale=180/pi;end
        plot(ax,times,scale*xf(indices(j),:),'b-','LineWidth',2.5,'DisplayName','Forward');
        plot(ax,times,scale*xb(indices(j),:),'r--','LineWidth',1.5,'DisplayName','Backward retrace');
        xlabel(ax,'Physical time t (s)');ylabel(ax,labels{j});legend(ax,'Location','best');
    end
    ax=nexttile(tl);semilogy(ax,times,max(scaled_error,eps),'k-','LineWidth',1.5);grid(ax,'on');
    xlabel(ax,'Physical time t (s)');ylabel(ax,'Maximum scaled error over 12 states');
    title(ax,'Error = max_i |x_{back,i}-x_{fwd,i}| / max(1, |x_{fwd,i}|)');
    figures(n)=fig;drawnow;
end
