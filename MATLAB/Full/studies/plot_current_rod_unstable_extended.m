% Extended unstable 4.2-deg trial: continue beyond the old 45-deg stop.
% No desired rod-rate feedback, no cubic theta term, no force saturation.

%% Adjustable parameters
 theta_values = 4.2;
 duration = 20;          % Requested horizon; stop before the theta=+/-90 singularity
 lean_limit_deg = 89;
 body_limit_deg = 89;
 speed = 1.2;
 rod_stop = Inf;           % Disable rod displacement stop
 force_limit = Inf;
 Q_error = [2 2 20 20];rho_force = 0.1;
 show_figures = true;
 save_figures = true;     % State space: PNG + FIG; state histories: PNG only
 output_dir = '';         % Empty: Full/results/current_rod_4p2_extended

%% Both trials start at r=0; only theta and phi_dot are nonzero
 full_root=fileparts(fileparts(mfilename('fullpath')));
 addpath(full_root,fullfile(full_root,'config'));
 if isempty(output_dir),output_dir=fullfile(full_root,'results','current_rod_4p2_extended');end
 if save_figures&&~isfolder(output_dir),mkdir(output_dir);end
 cfg=struct('theta0_deg',0,'duration',.001,'speed',speed,'rod_stop',rod_stop, ...
     'force_limit',force_limit,'lean_limit_deg',lean_limit_deg, ...
     'body_limit_deg',body_limit_deg,'plant','full','equilibrium_model','nonlinear', ...
     'rod_reference','state','track_rod_reference_rate',false,'theta_cubic_gain',0, ...
     'balance_gain',[],'show_figures',false,'save_figures',false,'save_data',false);
 captured=evalc('seed=run_study(''feedforward_comparison'',cfg);'); %#ok<NASGU>
 cfg=seed.config;cfg.duration=duration;
 feedback_design=balance_current_rod_design(seed.design,Q_error,rho_force,false);
 cfg.balance_gain=feedback_design.gain;
 opts=struct('theta_scale_deg',5,'rel_tol',1e-8,'abs_tol',1e-10, ...
     'max_step',.01,'tail_duration',2,'tail_error_deg',.1, ...
     'tail_span_deg',.05,'final_rate_tol',.01);
 cases=cell(1,numel(theta_values));
 figures=gobjects(numel(theta_values),2);rows=struct([]);
 fig_paths=cell(numel(theta_values),1);png_paths=cell(numel(theta_values),2);
 for k=1:numel(theta_values)
     x0=zeros(12,1);x0(2)=seed.design.V;x0(7)=deg2rad(theta_values(k));
     d=seed.design;d.ell=feedback_design.gain;
     d.C0=d.kappa*x0(7);d.omega_e=d.C0;d.Omega_e=d.omega_e;
     [d.r_e,d.F_e]=eigenline_reference(0,d.Omega_e,d);
     d.ye=[0;0;d.r_e;0;d.omega_e];d=balance_feedforward_diagnostics(d,cfg);
     result=simulate_theta_cubic_candidate(0,d,cfg,x0,opts);
     assert(~isempty(result.run),'Integration failed: %s',result.reason);
     status=char(result.reason);
     if ~isempty(result.run.event_index)
         stop_names={'lean limit','rod limit','body limit'};
         status=sprintf('%s at %.5g s',stop_names{result.run.event_index(end)},result.end_time_s);
     end
     cases{k}=seed;cases{k}.config=cfg;cases{k}.design=d;cases{k}.initial_state=x0;
     cases{k}.runs=struct('state',result.run);cases{k}.result=result;
     cases{k}.plot_comparison=struct('modes',{{'state'}}, ...
         'labels',{{sprintf('IC %.8g deg: %s',theta_values(k),status)}}, ...
         'colors',[.05 .3 .85],'styles',{{'-'}}, ...
         'heading',sprintf('Simple current FF + current rod | IC %.8g deg | extended angle range | %s',theta_values(k),status));
     figures(k,1)=plot_feedforward_comparison(cases{k},show_figures);
     figures(k,2)=plot_reduced_comparison_states(cases{k},show_figures);
     % Show the full continued trajectory in the local state-space panel.
     layout=findobj(figures(k,1),'Type','tiledlayout');ax=findobj(layout,'Type','axes');
     local=ax(arrayfun(@(a)a.Layout.Tile==2,ax));
     angles=rad2deg(result.run.X(:,7));
     xlim(local,[max(-89.9,min(angles)-2),min(89.9,max(angles)+2)]);
     % Mark where the previous 45-deg simulation would have stopped.
     cross=find(abs(angles)>=45,1);
     if ~isempty(cross)&&cross>1
         previous_stop_time=interp1(abs(angles(cross-1:cross)), ...
             result.run.t(cross-1:cross),45);
         layout=findobj(figures(k,2),'Type','tiledlayout');ax=findobj(layout,'Type','axes');
         for tile=[7 13]
             selected=ax(arrayfun(@(a)a.Layout.Tile==tile,ax));
             xline(selected,previous_stop_time,'k--','Previous 45 deg stop', ...
                 'HandleVisibility','off','LabelVerticalAlignment','bottom');
         end
     end
     set(figures(k,1),'Name',sprintf('Current rod IC %.8g deg: state space',theta_values(k)));
     set(figures(k,2),'Name',sprintf('Current rod IC %.8g deg: state histories',theta_values(k)));
     if save_figures
         tag=strrep(sprintf('%.8g',theta_values(k)),'.','p');
         fig_paths{k,1}=fullfile(output_dir,sprintf('current_rod_theta_%s_extended_state_space.fig',tag));
         png_paths{k,1}=fullfile(output_dir,sprintf('current_rod_theta_%s_extended_state_space.png',tag));
         png_paths{k,2}=fullfile(output_dir,sprintf('current_rod_theta_%s_extended_state_histories.png',tag));
         savefig(figures(k,1),fig_paths{k,1});
         exportgraphics(figures(k,1),png_paths{k,1},'Resolution',180);
         exportgraphics(figures(k,2),png_paths{k,2},'Resolution',180);
     end
     row=rmfield(result,{'run','strength','k3'});row.theta0_deg=theta_values(k);row.status=string(status);
     if isempty(rows),rows=row;else,rows(end+1)=row;end %#ok<SAGROW>
 end
 boundary=struct('config',cfg,'design',feedback_design,'cases',{cases}, ...
     'summary',struct2table(rows),'figures',figures,'fig_paths',{fig_paths},'png_paths',{png_paths});
 disp(boundary.summary(:,{'theta0_deg','accepted','end_time_s','peak_theta_deg', ...
     'peak_force_N','peak_rod_m','final_theta_deg','status'}));
 if save_figures,fprintf('State-space PNG/FIG and state-history PNG files saved to %s\n',output_dir);end
 % Each IC has its own state-space and state-history figures, invariant and
 % nominal target. A stopped trial ends at its actual stop time. Rod stop is
 % disabled. The 89-deg lean stop avoids the theta=+/-90 coordinate singularity.
 % This model does not simulate ground impact after a fall.
