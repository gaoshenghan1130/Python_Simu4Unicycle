% Forward simulation, then backward from the COMPLETE final forward state.
% Original controller references (including C0) remain fixed in both runs.
% Per IC: 3D state-space figure + full state/input histories. Display only.
theta_values=[4.1 4.2];
forward_duration=1;            % Forward from physical t=0 to t=1 s
backward_duration=2;           % Then backward from t=1 to t=-1 s (unless stopped)
speed=1.2;
lean_limit_deg=89;body_limit_deg=89;
rod_stop=Inf;force_limit=Inf;
Q_error=[2 2 20 20];rho_force=.1;
rel_tol=1e-12;abs_tol=1e-14;max_step=.001;mass_rcond_min=1e-10;
show_figures=true;
full_root=fileparts(fileparts(mfilename('fullpath')));
addpath(full_root,fullfile(full_root,'config'),fullfile(full_root,'analysis','invariant_surface'));
cfg=struct('theta0_deg',0,'duration',.001,'speed',speed,'rod_stop',rod_stop, ...
    'force_limit',force_limit,'lean_limit_deg',lean_limit_deg,'body_limit_deg',body_limit_deg, ...
    'plant','full','equilibrium_model','nonlinear','rod_reference','state', ...
    'track_rod_reference_rate',false,'theta_cubic_gain',0,'balance_gain',[], ...
    'show_figures',false,'save_figures',false,'save_data',false);
evalc('seed=run_study(''feedforward_comparison'',cfg);');
cfg=seed.config;cfg.duration=forward_duration;cfg.rel_tol=rel_tol;
cfg.abs_tol=abs_tol;cfg.max_step=max_step;cfg.mass_rcond_min=mass_rcond_min;
feedback_design=balance_current_rod_design(seed.design,Q_error,rho_force,false);
cfg.balance_gain=feedback_design.gain;
cases=cell(1,numel(theta_values));figures=gobjects(numel(theta_values),2);
vis='off';if show_figures,vis='on';end
for n=1:numel(theta_values)
    theta0=theta_values(n);x0=zeros(12,1);x0(2)=seed.design.V;x0(7)=deg2rad(theta0);
    d=seed.design;d.ell=feedback_design.gain;d.C0=d.kappa*x0(7);
    d.omega_e=d.C0;d.Omega_e=d.C0;
    [d.r_e,d.F_e]=eigenline_reference(0,d.Omega_e,d);
    d.ye=[0;0;d.r_e;0;d.omega_e];d=balance_feedforward_diagnostics(d,cfg);
    fprintf('IC %.1f deg: forward simulation...\n',theta0);
    forward=simulate_invariant_trajectory(x0,d,cfg,forward_duration,1);
    turn_time=forward.t(end);xturn=forward.X(end,:)';
    fprintf('  Backward from the full endpoint at t=%.9g s...\n',turn_time);
    backward=simulate_invariant_trajectory(xturn,d,cfg,backward_duration,-1,turn_time);
    assert(isequal(backward.X(1,:)',xturn));
    assert(all(diff(backward.t)<=0));
    % Report level drift relative to the ORIGINAL initial state, not the turn.
    backward.nonlinear_residual=backward.candidate.normalized-forward.initial_candidate.normalized;
    backward.linear_residual=backward.candidate.linear-forward.initial_candidate.linear;
    item=seed;item.config=cfg;item.design=d;item.initial_state=x0;
    item.runs=struct('forward',forward,'backward',backward);
    item.plot_comparison=struct('modes',{{'forward','backward'}}, ...
        'labels',{{'Forward','Backward from forward endpoint'}}, ...
        'colors',[.05 .3 .85;.85 .15 .1],'styles',{{'-','--'}}, ...
        'heading',sprintf('IC %.1f deg | backward from actual forward endpoint at t=%.4g s',theta0,turn_time));
    cases{n}=item;
    original=plot_approximate_invariant(item,false);
    fig=figure('Visible',vis,'Color','w','Position',[50 50 1550 700], ...
        'Name',sprintf('IC %.1f deg: backward from forward endpoint, state space',theta0));
    axes_all=findall(original,'Type','axes');
    for k=1:numel(axes_all)
        if ~strcmp(axes_all(k).ZLabel.String,'r (m)'),continue;end
        panel=2;if strcmp(axes_all(k).Title.String,'Wide view'),panel=1;end
        ax=copyobj(axes_all(k),fig);ax.Units='normalized';
        ax.Position=[.065+(panel-1)*.49 .16 .40 .73];
        objects=findall(ax,'Type','line');
        for j=1:numel(objects)
            if startsWith(objects(j).DisplayName,'Backward time'),objects(j).LineStyle='--';end
            if startsWith(objects(j).DisplayName,'Common initial'),objects(j).DisplayName='Original initial state (t=0)';end
        end
        surfaces=findall(ax,'Type','surface');
        for j=1:numel(surfaces)
            if contains(surfaces(j).DisplayName,'Eq.12.10')
                surfaces(j).FaceColor=[1 .85 .1];surfaces(j).FaceAlpha=.3;
            end
        end
        hold(ax,'on');plot3(ax,rad2deg(xturn(7)),xturn(3),xturn(9),'kd', ...
            'MarkerFaceColor','y','MarkerSize',8,'DisplayName','Forward endpoint / backward IC');
        if panel==1,legend(ax,'show','Location','best','FontSize',8);end
    end
    sgtitle(fig,sprintf('IC %.1f deg | forward: blue | backward from t=%.4g s: red | yellow: Eq.12.10',theta0,turn_time));
    close(original);figures(n,1)=fig;
    figures(n,2)=plot_reduced_comparison_states(item,show_figures);
    figures(n,2).Name=sprintf('IC %.1f deg: backward from forward endpoint, state histories',theta0);
    overlap=backward.t>=forward.t(1)&backward.t<=forward.t(end);
    reference=interp1(forward.t,forward.X,backward.t(overlap),'pchip');
    scaled=nan(size(backward.t));
    scaled(overlap)=max(abs(backward.X(overlap,:)-reference)./max(1,abs(reference)),[],2);
    cases{n}.retracing_scaled_error=scaled;
    fprintf('  Forward end: %.9g s (%s); backward end: %.9g s (%s).\n', ...
        turn_time,forward.stop_reason,backward.t(end),backward.stop_reason);
    fprintf('  Max scaled 12-state retracing error on overlapping times: %.6g (sampled forward interpolation).\n',max(scaled(overlap)));
    drawnow;
end
endpoint_study=struct('config',cfg,'cases',{cases},'figures',figures);
