% Tune ONLY the signed cubic theta coefficient. All four LQR gains stay fixed.
% F_theta=-eta*ell4*[e+strength*e^3/theta_scale^2], angles in radians.

%% Adjustable parameters
 theta0_deg = 1.5;                 % Initial theta [deg] -- change here
 duration = 20;
 speed = 1.2;
 target_theta_deg = 0;
 baseline_strength = -0.25;        % Current pre-tuning setting
 theta_scale_deg = 5;
 strength_grid = linspace(-10,0.25,81); % Coarse scan; negative = opposite sign
 refine_points = 25;               % Fine scan around coarse best
 validate_top = 5;                 % Recheck top candidates with tighter solver
 track_rod_reference_rate = true;  % false: original current FF + current rod
 Q_error = [2 2 20 20];rho_force = 0.1;
 force_limit = Inf;rod_stop = 0.4;
 tail_error_deg = 0.1;              % Must stay this close to target at end
 tail_span_deg = 0.05;              % Reject persistent lean oscillation
 final_rate_tol = 0.01;
 show_figures = true;

%% Matched plant, ICs and gains; no automatic files saved
 full_root = fileparts(fileparts(mfilename('fullpath')));
 addpath(full_root,fullfile(full_root,'config'));
 validateattributes(strength_grid,{'numeric'},{'vector','real','finite','nonempty'});
 validateattributes(theta_scale_deg,{'numeric'},{'real','finite','scalar','positive'});
 validateattributes(refine_points,{'numeric'},{'integer','scalar','>=',2});
 validateattributes(validate_top,{'numeric'},{'integer','scalar','positive'});
 p = model_parameters();x0 = zeros(12,1);x0(2) = speed/p.R;x0(7) = deg2rad(theta0_deg);
 cfg = struct('initial_state',x0,'theta0_deg',theta0_deg,'duration',.001, ...
     'speed',speed,'theta_target_deg',target_theta_deg,'rod_stop',rod_stop, ...
     'force_limit',force_limit,'plant','full','equilibrium_model','nonlinear', ...
     'rod_reference','state','track_rod_reference_rate',track_rod_reference_rate, ...
     'balance_gain',[],'show_figures',false,'save_figures',false,'save_data',false);
 captured = evalc('seed=run_study(''feedforward_comparison'',cfg);'); %#ok<NASGU>
 cfg = seed.config;cfg.duration = duration;
 feedback_design = balance_current_rod_design(seed.design,Q_error,rho_force,track_rod_reference_rate);
 d = seed.design;d.ell = feedback_design.gain;cfg.balance_gain = d.ell;
 coarse_opts = struct('theta_scale_deg',theta_scale_deg,'rel_tol',1e-6, ...
     'abs_tol',1e-8,'max_step',.03,'tail_duration',2, ...
     'tail_error_deg',tail_error_deg,'tail_span_deg',tail_span_deg, ...
     'final_rate_tol',final_rate_tol);
 strict_opts = coarse_opts;strict_opts.rel_tol = 1e-8;
 strict_opts.abs_tol = 1e-10;strict_opts.max_step = .01;
 scan_grid = unique([strength_grid(:);baseline_strength;0]);
 records = struct([]);
 fprintf('Scanning %d cubic strengths at theta0=%.3g deg, r0=0, duration=%g s.\n',numel(scan_grid),theta0_deg,duration);
 for j = 1:numel(scan_grid)
     r = simulate_theta_cubic_candidate(scan_grid(j),d,cfg,x0,coarse_opts);
     r.run = [];
     if isempty(records),records = r;else,records(end+1) = r;end %#ok<SAGROW>
     if mod(j,10)==0||j==numel(scan_grid)
         fprintf('Coarse scan %d/%d, accepted %d.\n',j,numel(scan_grid),sum([records.accepted]));drawnow;
     end
 end
 valid = find([records.accepted]);
 assert(~isempty(valid),'No settling candidate found. Inspect records/rejection reasons before widening the scan.');
 [~,i] = min([records(valid).overshoot_deg]);coarse_best = valid(i);
 left = max(1,coarse_best-1);right = min(numel(scan_grid),coarse_best+1);
 fine_grid = setdiff(linspace(scan_grid(left),scan_grid(right),refine_points)',scan_grid);
 for j = 1:numel(fine_grid)
     r = simulate_theta_cubic_candidate(fine_grid(j),d,cfg,x0,coarse_opts);
     r.run = [];records(end+1) = r; %#ok<SAGROW>
     if mod(j,10)==0||j==numel(fine_grid)
         fprintf('Fine scan %d/%d.\n',j,numel(fine_grid));drawnow;
     end
 end
 valid = find([records.accepted]);[~,order] = sort([records(valid).overshoot_deg]);
 contenders = valid(order(1:min(validate_top,numel(order))));
 baseline = simulate_theta_cubic_candidate(baseline_strength,d,cfg,x0,strict_opts);
 assert(~isempty(baseline.run),'Baseline integration failed: %s',baseline.reason);
 validated = repmat(baseline,1,numel(contenders));
 for j = 1:numel(contenders)
     validated(j) = simulate_theta_cubic_candidate(records(contenders(j)).strength,d,cfg,x0,strict_opts);
 end
 % Keep the current setting if tighter validation finds no improvement.
 options = [baseline validated];valid = find([options.accepted]);
 assert(~isempty(valid),'No tightly validated settling candidate found.');
 [~,i] = min([options(valid).overshoot_deg]);best = options(valid(i));
 scan_table = struct2table(rmfield(records,'run'));
 scan_table = sortrows(scan_table,'strength');
 comparison = seed;comparison.config = cfg;comparison.design = d;
 comparison.feedback_design = feedback_design;comparison.scan_table = scan_table;
 comparison.baseline = baseline;comparison.best = best;
 comparison.runs = struct('before',baseline.run,'after',best.run);
 comparison.plot_comparison = struct('modes',{{'before','after'}}, ...
     'labels',{{sprintf('Before: strength %.5g',baseline.strength),sprintf('Tuned: strength %.5g',best.strength)}}, ...
     'colors',[.85 .15 .1;.05 .3 .85],'styles',{{'-','-'}}, ...
     'heading',sprintf('Cubic theta tuning | IC %.3g deg | same linear gains | overshoot %.3g to %.3g deg', ...
                       theta0_deg,baseline.overshoot_deg,best.overshoot_deg));
 comparison.figures = [plot_feedforward_comparison(comparison,show_figures), ...
                      plot_reduced_comparison_states(comparison,show_figures)];
 % Reuse the force tile for the scan: still exactly TWO figures in total.
 tl = findobj(comparison.figures(1),'Type','tiledlayout');axes_list = findobj(tl,'Type','axes');
 scan_axis = axes_list(arrayfun(@(a)a.Layout.Tile==4,axes_list));
 cla(scan_axis,'reset');hold(scan_axis,'on');grid(scan_axis,'on');
 accepted = scan_table.accepted;
 plot(scan_axis,scan_table.strength(accepted),scan_table.overshoot_deg(accepted),'.-', ...
     'Color',[.3 .3 .3],'DisplayName','Scan: settled');
 rejected = ~accepted & isfinite(scan_table.overshoot_deg);
 plot(scan_axis,scan_table.strength(rejected),scan_table.overshoot_deg(rejected),'x', ...
     'Color',[.7 .7 .7],'DisplayName','Rejected: stop / not settled');
 plot(scan_axis,baseline.strength,baseline.overshoot_deg,'ro','MarkerFaceColor','r','DisplayName','Before (validated)');
 plot(scan_axis,best.strength,best.overshoot_deg,'bo','MarkerFaceColor','b','DisplayName','Best (validated)');
 xlabel(scan_axis,'Signed cubic strength');ylabel(scan_axis,'Absolute theta overshoot (deg)');
 title(scan_axis,'Only settling candidates eligible');legend(scan_axis,'Location','best','FontSize',8);
 set(comparison.figures(1),'Name','Cubic tuning: state space + scan');
 set(comparison.figures(2),'Name','Cubic tuning: before vs after states');
 summary = struct2table(rmfield([baseline best],'run'));comparison.summary = summary;
 disp(summary(:,{'strength','k3','accepted','overshoot_deg','peak_theta_deg','peak_force_N','peak_rod_m','final_theta_deg'}));
 fprintf('Best signed strength = %.10g; theta_cubic_gain = %.10g rad^-2.\n',best.strength,best.k3);
 if best.strength<=min(scan_grid)||best.strength>=max(scan_grid)
     warning('Best result lies at scan boundary. Enlarge strength_grid before calling it an interior optimum.');
 end
 % Objective=max(0,max(abs(theta-theta_e))-abs(theta0-theta_e)).
 % This tunes a single initial condition, not the full region of attraction.
