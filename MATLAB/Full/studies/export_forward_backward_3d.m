% Re-simulate and display forward/backward trajectories with Eq.12.10.
% Two figures only (one per IC); no files are loaded or saved.
%% Adjustable parameters
theta_values=[4.1 4.2];
forward_duration=20;
backward_duration=20;          % May stop early at a state/conditioning limit
speed=1.2;
lean_limit_deg=89;body_limit_deg=89;
rod_stop=Inf;force_limit=Inf;
Q_error=[2 2 20 20];rho_force=.1;
rel_tol=1e-8;abs_tol=1e-10;max_step=.01;mass_rcond_min=1e-10;

%% Same controller and initial states as the original simulations
full_root=fileparts(fileparts(mfilename('fullpath')));
addpath(full_root,fullfile(full_root,'config'),fullfile(full_root,'analysis','invariant_surface'));
cfg=struct('theta0_deg',0,'duration',.001,'speed',speed, ...
    'rod_stop',rod_stop,'force_limit',force_limit,'lean_limit_deg',lean_limit_deg, ...
    'body_limit_deg',body_limit_deg,'plant','full','equilibrium_model','nonlinear', ...
    'rod_reference','state','track_rod_reference_rate',false,'theta_cubic_gain',0, ...
    'balance_gain',[],'show_figures',false,'save_figures',false,'save_data',false);
evalc('seed=run_study(''feedforward_comparison'',cfg);');
cfg=seed.config;cfg.duration=forward_duration;
cfg.rel_tol=rel_tol;cfg.abs_tol=abs_tol;cfg.max_step=max_step;cfg.mass_rcond_min=mass_rcond_min;
feedback_design=balance_current_rod_design(seed.design,Q_error,rho_force,false);
cfg.balance_gain=feedback_design.gain;
cases=cell(1,numel(theta_values));figures=gobjects(1,numel(theta_values));
for n=1:numel(theta_values)
    theta0=theta_values(n);
    x0=zeros(12,1);x0(2)=seed.design.V;x0(7)=deg2rad(theta0);
    d=seed.design;d.ell=feedback_design.gain;d.C0=d.kappa*x0(7);
    d.omega_e=d.C0;d.Omega_e=d.C0;
    [d.r_e,d.F_e]=eigenline_reference(0,d.Omega_e,d);
    d.ye=[0;0;d.r_e;0;d.omega_e];d=balance_feedforward_diagnostics(d,cfg);
    fprintf('IC %.1f deg: simulating forward and backward...\n',theta0);
    forward=simulate_invariant_trajectory(x0,d,cfg,forward_duration,1);
    backward=simulate_invariant_trajectory(x0,d,cfg,backward_duration,-1);
    assert(isequal(forward.X(1,:)',x0)&&isequal(backward.X(1,:)',x0));
    cases{n}=struct('design',d,'config',cfg,'initial_state',x0, ...
        'runs',struct('forward',forward,'backward',backward));
    original=plot_approximate_invariant(cases{n},false);
    axes_all=findall(original,'Type','axes');
    spatial=gobjects(0);
    for k=1:numel(axes_all)
        if strcmp(axes_all(k).ZLabel.String,'r (m)')
            spatial(end+1)=axes_all(k); %#ok<SAGROW>
        end
    end
    assert(numel(spatial)==2,'Expected wide and local 3D axes.');
    fig=figure('Visible','on','Color','w','Position',[50 50 1550 700], ...
        'Name',sprintf('IC %.1f deg: forward (blue), backward (red)',theta0));
    for k=1:2
        if strcmp(spatial(k).Title.String,'Wide view'),panel=1;else,panel=2;end
        ax=copyobj(spatial(k),fig);
        ax.Units='normalized';ax.Position=[.065+(panel-1)*.49 .16 .40 .73];
        surfaces=findall(ax,'Type','surface');
        for j=1:numel(surfaces)
            if contains(surfaces(j).DisplayName,'Eq.12.10')
                surfaces(j).FaceColor=[1 .85 .1];
                surfaces(j).FaceAlpha=.3;
            end
        end
        if panel==1,legend(ax,'show','Location','best','FontSize',8);end
        assert(numel(findall(ax,'Type','surface'))==2);
        lines=findall(ax,'Type','line');
        names={lines.DisplayName};
        assert(any(startsWith(names,'Forward time'))&&any(startsWith(names,'Backward time')));
    end
    sgtitle(fig,sprintf('Initial lean %.1f deg | forward: blue | backward: red | yellow: Eq.12.10',theta0));
    figures(n)=fig;close(original);drawnow;
    fprintf('  Forward: t=%.6g s (%s); backward: t=%.6g s (%s).\n', ...
        forward.t(end),forward.stop_reason,backward.t(end),backward.stop_reason);
end
study=struct('config',cfg,'feedback_design',feedback_design,'cases',{cases},'figures',figures);
