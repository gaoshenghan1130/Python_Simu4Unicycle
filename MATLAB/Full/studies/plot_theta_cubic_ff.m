% Keep theta feedback and add a signed cubic theta-error term.
% Both runs use nonlinear current force FF and current rod reference.

%% Adjustable parameters
 theta0_deg = 1.5;          % Initial theta [deg] -- change here
 duration = 20;
 speed = 1.2;
 target_theta_deg = 0;
 track_rod_reference_rate = true; % false: original current-rod controller
 Q_error = [2 2 20 20];
 rho_force = 0.1;
 cubic_strength = -0.25;     % Signed cubic/linear ratio at theta_scale_deg
 theta_scale_deg = 5;       % Makes the cubic strength independent of angle units
 force_limit = Inf;
 rod_stop = 0.4;
 show_figures = true;
 % theta contribution: -eta*ell4*[e + cubic_strength*e^3/theta_scale^2].
 % Angles used by the controller are radians. Linear gains are IDENTICAL.

%% All ICs zero except theta and phi_dot; no files saved
 full_root = fileparts(fileparts(mfilename('fullpath')));
 addpath(full_root,fullfile(full_root,'config'));
 validateattributes(theta_scale_deg,{'numeric'},{'real','finite','scalar','positive'});
 validateattributes(cubic_strength,{'numeric'},{'real','finite','scalar'});
 p = model_parameters();x0 = zeros(12,1);
 x0(2) = speed/p.R;x0(7) = deg2rad(theta0_deg);
 cfg = struct('initial_state',x0,'theta0_deg',theta0_deg,'duration',.001, ...
     'speed',speed,'theta_target_deg',target_theta_deg,'rod_stop',rod_stop, ...
     'force_limit',force_limit,'plant','full','equilibrium_model','nonlinear', ...
     'rod_reference','state','track_rod_reference_rate',track_rod_reference_rate, ...
     'balance_gain',[],'show_figures',false,'save_figures',false,'save_data',false);
 captured = evalc('seed=run_study(''feedforward_comparison'',cfg);'); %#ok<NASGU>
 feedback_design = balance_current_rod_design(seed.design,Q_error,rho_force,track_rod_reference_rate);
 cfg.balance_gain = feedback_design.gain;cfg.duration = duration;
 cfg.theta_cubic_gain = 0;
 captured = evalc('linear_study=run_study(''feedforward_comparison'',cfg);'); %#ok<NASGU>
 cfg.theta_cubic_gain = cubic_strength/deg2rad(theta_scale_deg)^2;
 captured = evalc('cubic_study=run_study(''feedforward_comparison'',cfg);'); %#ok<NASGU>
 assert(isequal(linear_study.design.ell,cubic_study.design.ell));
 assert(isequal(linear_study.initial_state,cubic_study.initial_state));

%% Exactly two comparison figures
 comparison = cubic_study;
 comparison.feedback_design = feedback_design;
 comparison.cubic_strength = cubic_strength;comparison.theta_scale_deg = theta_scale_deg;
 comparison.runs = struct('theta_linear',linear_study.runs.state, ...
                          'theta_cubic',cubic_study.runs.state);
 comparison.plot_comparison = struct( ...
     'modes',{{'theta_linear','theta_cubic'}}, ...
     'labels',{{'Linear theta feedback','Linear theta + signed cubic theta error'}}, ...
     'colors',[.85 .15 .1;.05 .3 .85],'styles',{{'-','-'}}, ...
     'heading',sprintf('Current FF + current rod | reference rate: %d | cubic strength %.3g at %.3g deg | same gains', ...
                       track_rod_reference_rate,cubic_strength,theta_scale_deg));
 comparison.figures = [plot_feedforward_comparison(comparison,show_figures), ...
                      plot_reduced_comparison_states(comparison,show_figures)];
 set(comparison.figures(1),'Name','Cubic theta error: state space');
 set(comparison.figures(2),'Name','Cubic theta error: state histories');
 metrics = [linear_study.metrics(linear_study.metrics.mode=="state",:); ...
            cubic_study.metrics(cubic_study.metrics.mode=="state",:)];
 metrics.mode = string(comparison.plot_comparison.labels(:));comparison.metrics = metrics;
 disp(metrics(:,{'mode','completed','peak_lean_deg','final_lean_deg','peak_force_N','peak_rod_cm','end_time_s'}));
 fprintf('Cubic coefficient = %.8g rad^-2; same ell =\n',cfg.theta_cubic_gain);
 disp(feedback_design.gain);
 % A cubic term leaves the origin linearization unchanged. It does not
 % guarantee lower overshoot or stabilization away from the origin.
