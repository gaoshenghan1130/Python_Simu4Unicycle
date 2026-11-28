% Standalone backward-in-time simulation: SAME simple closed-loop controller.
% ode45 integrates physical time [0,-backward_duration]; gains are not negated.

%% Adjustable parameters
 theta_values = [4.1 4.2];
 backward_duration = 20;    % Requested |t|; actual integration may stop earlier
 speed = 1.2;
 lean_limit_deg = 89;body_limit_deg = 89;
 rod_stop = Inf;force_limit = Inf;
 Q_error = [2 2 20 20];rho_force = 0.1;
 rel_tol = 1e-8;abs_tol = 1e-10;max_step = .01;
 mass_rcond_min = 1e-10;
 show_figures = true;save_figures = true;
 output_dir = '';

%% All initial states zero except theta and phi_dot
 full_root=fileparts(fileparts(mfilename('fullpath')));
 addpath(full_root,fullfile(full_root,'config'),fullfile(full_root,'analysis','invariant_surface'));
 if isempty(output_dir),output_dir=fullfile(full_root,'results','current_rod_backward');end
 if save_figures&&~isfolder(output_dir),mkdir(output_dir);end
 cfg=struct('theta0_deg',0,'duration',.001,'speed',speed, ...
     'rod_stop',rod_stop,'force_limit',force_limit,'lean_limit_deg',lean_limit_deg, ...
     'body_limit_deg',body_limit_deg,'plant','full','equilibrium_model','nonlinear', ...
     'rod_reference','state','track_rod_reference_rate',false,'theta_cubic_gain',0, ...
     'balance_gain',[],'show_figures',false,'save_figures',false,'save_data',false);
 captured=evalc('seed=run_study(''feedforward_comparison'',cfg);'); %#ok<NASGU>
 cfg=seed.config;cfg.duration=backward_duration;
 cfg.rel_tol=rel_tol;cfg.abs_tol=abs_tol;cfg.max_step=max_step;cfg.mass_rcond_min=mass_rcond_min;
 feedback_design=balance_current_rod_design(seed.design,Q_error,rho_force,false);
 cfg.balance_gain=feedback_design.gain;
 cases=cell(1,numel(theta_values));figures=gobjects(numel(theta_values),2);rows=struct([]);
 for k=1:numel(theta_values)
     x0=zeros(12,1);x0(2)=seed.design.V;x0(7)=deg2rad(theta_values(k));
     d=seed.design;d.ell=feedback_design.gain;d.C0=d.kappa*x0(7);
     d.omega_e=d.C0;d.Omega_e=d.omega_e;
     [d.r_e,d.F_e]=eigenline_reference(0,d.Omega_e,d);
     d.ye=[0;0;d.r_e;0;d.omega_e];d=balance_feedforward_diagnostics(d,cfg);
     run_back=simulate_invariant_trajectory(x0,d,cfg,backward_duration,-1);
     assert(isequal(run_back.X(1,:)',x0)&&all(diff(run_back.t)<=0));
     cases{k}=seed;cases{k}.config=cfg;cases{k}.design=d;cases{k}.initial_state=x0;
     cases{k}.plot_backward_only=true;cases{k}.runs=struct('backward',run_back);
     cases{k}.plot_comparison=struct('modes',{{'backward'}}, ...
         'labels',{{sprintf('Backward: %s at t=%.5g s',run_back.stop_reason,run_back.t(end))}}, ...
         'colors',[.85 .15 .1],'styles',{{'-'}}, ...
         'heading',sprintf('IC %.4g deg | backward only: t=0 toward t<0',theta_values(k)));
     figures(k,1)=plot_approximate_invariant(cases{k},show_figures);
     figures(k,2)=plot_reduced_comparison_states(cases{k},show_figures);
     % Use the actual short negative-time range, without a long forward branch.
     layout=findobj(figures(k,2),'Type','tiledlayout');axes_list=findobj(layout,'Type','axes');
     for j=1:numel(axes_list),xlim(axes_list(j),[run_back.t(end) 0]);end
     residual_axis=axes_list(arrayfun(@(a)a.Layout.Tile==16,axes_list));
     cla(residual_axis,'reset');hold(residual_axis,'on');grid(residual_axis,'on');
     plot(residual_axis,run_back.t,run_back.linear_residual,'--','Color',[.45 .45 .45], ...
         'DisplayName','Linear invariant residual');
     plot(residual_axis,run_back.t,run_back.nonlinear_residual,'Color',[.85 .15 .1], ...
         'DisplayName','Eq.12.10 residual');
     xlabel(residual_axis,'Physical time t (s)');ylabel(residual_axis,'Normalized residual (rad/s)');
     xlim(residual_axis,[run_back.t(end) 0]);legend(residual_axis,'Location','best','FontSize',7);
     set(figures(k,1),'Name',sprintf('Backward IC %.4g deg: state space',theta_values(k)));
     set(figures(k,2),'Name',sprintf('Backward IC %.4g deg: state histories',theta_values(k)));
     if save_figures
         tag=strrep(sprintf('%.8g',theta_values(k)),'.','p');
         base=fullfile(output_dir,['theta_' tag '_backward']);
         savefig(figures(k,1),[base '_state_space.fig']);
         exportgraphics(figures(k,1),[base '_state_space.png'],'Resolution',180);
         exportgraphics(figures(k,2),[base '_state_histories.png'],'Resolution',180);
     end
     row=struct('theta0_deg',theta_values(k),'end_time_s',run_back.t(end), ...
         'completed',run_back.completed,'stop_reason',run_back.stop_reason, ...
         'max_linear_residual',max(abs(run_back.linear_residual)), ...
         'max_nonlinear_residual',max(abs(run_back.nonlinear_residual)));
     if isempty(rows),rows=row;else,rows(end+1)=row;end %#ok<SAGROW>
 end
 backward_study=struct('config',cfg,'feedback_design',feedback_design,'cases',{cases}, ...
     'metrics',struct2table(rows),'figures',figures);
 disp(backward_study.metrics);
 if save_figures,fprintf('Exported state-space PNG/FIG and state-history PNG to %s\n',output_dir);end
 % Yellow: Eq.12.10 level surface at this IC. It is approximate, not exact.
 % Do not interpret an early stop or numerical failure as a past equilibrium.
