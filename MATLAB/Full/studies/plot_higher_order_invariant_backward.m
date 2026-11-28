% Gabor Eq.12.10 candidate surface + forward/backward closed-loop trajectories.
% Simple current force FF + current rod reference, no rate term or cubic term.

%% Adjustable parameters
 theta_values = [4.1 4.2];       % Same ICs as the stable/unstable simulations
 forward_duration = 20;
 backward_duration = 20;        % Requested |t|; may stop much earlier
 speed = 1.2;
 lean_limit_deg = 89;           % Avoid the theta=+/-90 coordinate singularity
 body_limit_deg = 89;
 rod_stop = Inf;force_limit = Inf;
 Q_error = [2 2 20 20];rho_force = 0.1;
 rel_tol = 1e-8;abs_tol = 1e-10;max_step = .01;
 mass_rcond_min = 1e-10;        % Stop before an unreliable inertia-matrix solve
 show_figures = true;
 plot_state_history = true;     % State/input curves for each IC
 save_figures = true;           % State space PNG+FIG; state histories PNG only
 output_dir = '';

%% Same plant/controller/ICs as before; backward means physical t<0
 full_root=fileparts(fileparts(mfilename('fullpath')));
 addpath(full_root,fullfile(full_root,'config'),fullfile(full_root,'analysis','invariant_surface'));
 if isempty(output_dir),output_dir=fullfile(full_root,'results','higher_order_invariant_backward');end
 if save_figures&&~isfolder(output_dir),mkdir(output_dir);end
 cfg=struct('theta0_deg',0,'duration',.001,'speed',speed, ...
     'rod_stop',rod_stop,'force_limit',force_limit,'lean_limit_deg',lean_limit_deg, ...
     'body_limit_deg',body_limit_deg,'plant','full','equilibrium_model','nonlinear', ...
     'rod_reference','state','track_rod_reference_rate',false,'theta_cubic_gain',0, ...
     'balance_gain',[],'show_figures',false,'save_figures',false,'save_data',false);
 captured=evalc('seed=run_study(''feedforward_comparison'',cfg);'); %#ok<NASGU>
 cfg=seed.config;cfg.rel_tol=rel_tol;cfg.abs_tol=abs_tol;cfg.max_step=max_step;cfg.mass_rcond_min=mass_rcond_min;
 feedback_design=balance_current_rod_design(seed.design,Q_error,rho_force,false);
 cfg.balance_gain=feedback_design.gain;cfg.duration=forward_duration;
 cases=cell(1,numel(theta_values));figures=gobjects(0);rows=struct([]);
 for k=1:numel(theta_values)
     x0=zeros(12,1);x0(2)=seed.design.V;x0(7)=deg2rad(theta_values(k));
     d=seed.design;d.ell=feedback_design.gain;d.C0=d.kappa*x0(7);
     d.omega_e=d.C0;d.Omega_e=d.omega_e;
     [d.r_e,d.F_e]=eigenline_reference(0,d.Omega_e,d);
     d.ye=[0;0;d.r_e;0;d.omega_e];d=balance_feedforward_diagnostics(d,cfg);
     fprintf('IC %.4g deg: forward integration...\n',theta_values(k));
     forward=simulate_invariant_trajectory(x0,d,cfg,forward_duration,1);
     fprintf('IC %.4g deg: backward integration...\n',theta_values(k));
     backward=simulate_invariant_trajectory(x0,d,cfg,backward_duration,-1);
     assert(isequal(forward.X(1,:)',x0)&&isequal(backward.X(1,:)',x0));
     assert(all(diff(forward.t)>=0)&&all(diff(backward.t)<=0));
     cases{k}=seed;cases{k}.config=cfg;cases{k}.design=d;cases{k}.initial_state=x0;
     cases{k}.runs=struct('forward',forward,'backward',backward);
     cases{k}.plot_comparison=struct('modes',{{'forward','backward'}}, ...
         'labels',{{'Forward time','Backward time'}}, ...
         'colors',[.05 .3 .85;.85 .15 .1],'styles',{{'-','-'}}, ...
         'heading',sprintf('IC %.4g deg | same closed loop | forward/backward physical time',theta_values(k)));
     fig=plot_approximate_invariant(cases{k},show_figures);figures(end+1)=fig; %#ok<SAGROW>
     tag=strrep(sprintf('%.8g',theta_values(k)),'.','p');
     if save_figures
         base=fullfile(output_dir,['theta_' tag '_higher_order_invariant_backward']);
         savefig(fig,[base '.fig']);exportgraphics(fig,[base '.png'],'Resolution',180);
     end
     if plot_state_history
         history=plot_reduced_comparison_states(cases{k},show_figures);figures(end+1)=history; %#ok<SAGROW>
         if save_figures,exportgraphics(history,fullfile(output_dir,['theta_' tag '_states.png']),'Resolution',180);end
     end
     trajectories={forward,backward};
     for j=1:2
         q=trajectories{j};a=q.candidate;elapsed=max(abs(q.t(end)),eps);
         row=struct('theta0_deg',theta_values(k),'direction',q.direction, ...
             'end_time_s',q.t(end),'completed',q.completed,'stop_reason',q.stop_reason, ...
             'max_linear_residual',max(abs(q.linear_residual)), ...
             'max_nonlinear_residual',max(abs(q.nonlinear_residual)), ...
             'rms_linear_residual',sqrt(abs(trapz(q.t,q.linear_residual.^2))/elapsed), ...
             'rms_nonlinear_residual',sqrt(abs(trapz(q.t,q.nonlinear_residual.^2))/elapsed), ...
             'max_reduction_mismatch',max(abs(a.reduction_mismatch)), ...
             'max_body_deg',max(abs(rad2deg(q.X(:,10)))), ...
             'max_speed_error_m_s',max(abs(d.p.R*(q.X(:,2)-q.X(:,3).*tan(q.X(:,7)))-speed)));
         if isempty(rows),rows=row;else,rows(end+1)=row;end %#ok<SAGROW>
         fprintf('  direction %+d: t=%.6g s, %s; max residual linear %.5g, Eq12.10 %.5g rad/s.\n', ...
             q.direction,q.t(end),q.stop_reason,row.max_linear_residual,row.max_nonlinear_residual);
     end
 end
 study=struct('config',cfg,'feedback_design',feedback_design,'cases',{cases}, ...
     'metrics',struct2table(rows),'figures',figures);
 disp(study.metrics(:,{'theta0_deg','direction','end_time_s','stop_reason', ...
     'max_linear_residual','max_nonlinear_residual','rms_linear_residual','rms_nonlinear_residual'}));
 % Yellow surface: H(theta,sigma3,r)=H(initial), each IC separately.
 % H/c and sigma3+kappa*theta have matching linearization and units rad/s.
 % Level residuals are compared; they are NOT Euclidean distances to surfaces.
 % Eq.12.9 has nonzero RHS even in the reduced model. Full-plant pitch/speed
 % transients add a further mismatch. No exact conservation is assumed.
 % Backward integration of a stable closed loop is ill-conditioned: report
 % actual stop times, and do not infer a remote past attractor from a short run.
