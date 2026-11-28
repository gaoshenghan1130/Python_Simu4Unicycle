% Compare recoverable initial lean with/without desired rod-rate feedback.
% Both current FF + current rod; separately designed gains; no cubic term.

%% Adjustable parameters
 theta_max_deg = 8;       % Scan both signs from zero to this magnitude
 theta_step_deg = 0.25;
 boundary_tol_deg = 0.005;
 duration = 20;
 speed = 1.2;
 rod_stop = 0.4;          % Simulation stroke [m], not a hardware stroke claim
 force_limit = Inf;
 Q_error = [2 2 20 20];rho_force = 0.1;
 Q_rate_error = [2 2 20 20];rho_rate_force = 0.1;
 tail_error_deg = 0.1;tail_span_deg = 0.05;final_rate_tol = 0.01;
 show_figures = true;

%% Initial states: only theta and phi_dot nonzero
 full_root = fileparts(fileparts(mfilename('fullpath')));
 addpath(full_root,fullfile(full_root,'config'));
 validateattributes(theta_max_deg,{'numeric'},{'scalar','real','finite','positive','<',45});
 validateattributes(theta_step_deg,{'numeric'},{'scalar','real','finite','positive'});
 validateattributes(boundary_tol_deg,{'numeric'},{'scalar','real','finite','positive'});
 cfg = struct('theta0_deg',0,'duration',.001,'speed',speed,'rod_stop',rod_stop, ...
     'force_limit',force_limit,'plant','full','equilibrium_model','nonlinear', ...
     'rod_reference','state','balance_gain',[],'theta_cubic_gain',0, ...
     'show_figures',false,'save_figures',false,'save_data',false);
 captured = evalc('seed=run_study(''feedforward_comparison'',cfg);'); %#ok<NASGU>
 cfg = seed.config;cfg.duration = duration;
 designs = {balance_current_rod_design(seed.design,Q_error,rho_force,false), ...
            balance_current_rod_design(seed.design,Q_rate_error,rho_rate_force,true)};
 names = ["Current FF + current rod";"Current FF + current rod + reference rate"];
 opts = struct('theta_scale_deg',5,'rel_tol',1e-7,'abs_tol',1e-9, ...
     'max_step',.02,'tail_duration',2,'tail_error_deg',tail_error_deg, ...
     'tail_span_deg',tail_span_deg,'final_rate_tol',final_rate_tol);
 strict_opts = opts;strict_opts.rel_tol = 1e-8;
 strict_opts.abs_tol = 1e-10;strict_opts.max_step = .01;
 magnitudes = unique([0:theta_step_deg:theta_max_deg theta_max_deg]);
 records = struct([]);bounds = struct([]);
 for controller = 1:2
     for direction = [1 -1]
         fprintf('%s: scanning theta sign %+d.\n',names(controller),direction);
         accepted = false(size(magnitudes));
         for j = 1:numel(magnitudes)
             result = trial(direction*magnitudes(j),controller,seed.design,designs,cfg,opts);
             accepted(j) = result.accepted;
             row = compact(result,names(controller),direction*magnitudes(j),"coarse");
             if isempty(records),records=row;else,records(end+1)=row;end %#ok<SAGROW>
         end
         first_fail = find(~accepted,1);
         assert(isempty(first_fail)||first_fail>1,'Controller did not recover from upright.');
         if isempty(first_fail)
             low = theta_max_deg;high = NaN;limit_reason = "scan cap; boundary not found";
         else
             low = magnitudes(first_fail-1);high = magnitudes(first_fail);
             assert(~any(accepted(first_fail+1:end)), ...
                 'Disconnected recovery windows found; inspect records instead of using a single boundary.');
             % Confirm both bracket ends at tighter tolerance before refinement.
             low_result = trial(direction*low,controller,seed.design,designs,cfg,strict_opts);
             high_result = trial(direction*high,controller,seed.design,designs,cfg,strict_opts);
             assert(low_result.accepted&&~high_result.accepted,'Coarse/strict boundary classification differs.');
             while high-low>boundary_tol_deg
                 mid = (low+high)/2;
                 result = trial(direction*mid,controller,seed.design,designs,cfg,strict_opts);
                 records(end+1)=compact(result,names(controller),direction*mid,"refine"); %#ok<SAGROW>
                 if result.accepted,low=mid;else,high=mid;end
             end
             high_result = trial(direction*high,controller,seed.design,designs,cfg,strict_opts);
             limit_reason = high_result.reason;
             if ~isempty(high_result.run)&&~isempty(high_result.run.event_index)
                 event_names=["lean limit","rod limit","body limit"];
                 limit_reason=event_names(high_result.run.event_index(end));
             end
         end
         low_result = trial(direction*low,controller,seed.design,designs,cfg,strict_opts);
         assert(low_result.accepted,'Reported recoverable endpoint failed strict validation.');
         row = struct('controller',names(controller),'direction',direction, ...
             'recoverable_magnitude_deg',low,'first_failure_magnitude_deg',high, ...
             'boundary_width_deg',high-low,'failure_reason',limit_reason, ...
             'peak_lean_deg',low_result.peak_theta_deg,'peak_force_N',low_result.peak_force_N, ...
             'peak_rod_m',low_result.peak_rod_m);
         if isempty(bounds),bounds=row;else,bounds(end+1)=row;end %#ok<SAGROW>
         fprintf('  sign %+d: recover %.6g deg; fail %.6g deg (%s).\n',direction,low,high,limit_reason);
     end
 end
 recovery = struct('config',cfg,'designs',{designs},'records',struct2table(records), ...
                   'boundaries',struct2table(bounds),'boundary_tolerance_deg',boundary_tol_deg);
 disp(recovery.boundaries);

%% Two figures at a common positive IC separating the observed boundaries
 positive = recovery.boundaries(recovery.boundaries.direction==1,:);
 lower = min(positive.recoverable_magnitude_deg);upper = max(positive.recoverable_magnitude_deg);
 if upper-lower>boundary_tol_deg
     comparison_theta_deg=(lower+upper)/2;
 else
     comparison_theta_deg=lower;
 end
 before=trial(comparison_theta_deg,1,seed.design,designs,cfg,strict_opts);
 after=trial(comparison_theta_deg,2,seed.design,designs,cfg,strict_opts);
 assert(~isempty(before.run)&&~isempty(after.run),'Unable to plot common-IC comparison.');
 comparison=seed;comparison.config=cfg;
 comparison.design=design_for_ic(seed.design,designs{2}.gain,comparison_theta_deg,cfg);
 comparison.runs=struct('current_rod',before.run,'current_rod_rate',after.run);
 comparison.plot_comparison=struct('modes',{{'current_rod','current_rod_rate'}}, ...
     'labels',{{char(names(1)),char(names(2))}}, ...
     'colors',[.85 .15 .1;.05 .3 .85],'styles',{{'-','-'}}, ...
     'heading',sprintf('Recovery comparison | common IC %.5g deg | no cubic feedback | F unlimited',comparison_theta_deg));
 comparison.figures=[plot_feedforward_comparison(comparison,show_figures), ...
                    plot_reduced_comparison_states(comparison,show_figures)];
 set(comparison.figures(1),'Name','Reference-rate recovery: state space');
 set(comparison.figures(2),'Name','Reference-rate recovery: state histories');
 recovery.comparison_theta_deg=comparison_theta_deg;
 recovery.comparison_metrics=struct2table([compact(before,names(1),comparison_theta_deg,"comparison"), ...
                                         compact(after,names(2),comparison_theta_deg,"comparison")]);
 disp(recovery.comparison_metrics);
 % A 1-D IC slice under these limits and a 20-s recovery criterion, not a
 % proof of the complete nonlinear region of attraction. No files saved.

function result=trial(theta_deg,controller,d,designs,cfg,opts)
 cfg.track_rod_reference_rate=controller==2;
 cfg.balance_gain=designs{controller}.gain;
 d=design_for_ic(d,cfg.balance_gain,theta_deg,cfg);
 x0=zeros(12,1);x0(2)=d.V;x0(7)=deg2rad(theta_deg);
 result=simulate_theta_cubic_candidate(0,d,cfg,x0,opts);
end
function d=design_for_ic(d,gain,theta_deg,cfg)
 d.ell=gain;d.C0=d.kappa*deg2rad(theta_deg);
 d.omega_e=d.C0-d.kappa*d.theta_e;d.Omega_e=d.omega_e/cos(d.theta_e);
 [d.r_e,d.F_e]=eigenline_reference(d.theta_e,d.Omega_e,d);
 d.ye=[0;0;d.r_e;d.theta_e;d.omega_e];
 d=balance_feedforward_diagnostics(d,cfg);
end
function row=compact(result,name,theta_deg,stage)
 row=rmfield(result,{'run','strength','k3'});
 row.controller=name;row.theta0_deg=theta_deg;row.stage=stage;
end
