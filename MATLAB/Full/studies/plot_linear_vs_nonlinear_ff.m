% Overlay previous linear-reference FF and new nonlinear-reference FF.
% BOTH controllers are simulated in the SAME nonlinear full plant.

%% Adjustable parameters
 theta0_deg = 3.0;      % Initial lean angle [deg] -- change here
 duration = 20;        % Simulation duration [s]
 speed = 1.2;          % phi_dot(0) = speed/R [rad/s]
 rod_reference = 'fixed'; % 'fixed' or 'state', applied to both controllers
 target_theta_deg = 0;
 rod_stop = 0.4;        % Rod limit [m], unchanged between the two runs
 force_limit = Inf;     % No force saturation for either controller
 balance_gain = [-19.056143117255864, 44.218991666780859, ...
                 664.66173868408646, -69.083084357440868];
 show_figures = true;

%% Identical initial conditions and gains; no files saved
 full_root = fileparts(fileparts(mfilename('fullpath')));
 addpath(full_root,fullfile(full_root,'config'));
 p = model_parameters();
 x0 = zeros(12,1);
 x0(2) = speed/p.R;
 x0(7) = deg2rad(theta0_deg);
 common = struct('theta0_deg',theta0_deg,'initial_state',x0, ...
     'rod0',0,'yaw_rate0',0,'duration',duration,'speed',speed, ...
     'theta_target_deg',target_theta_deg,'rod_stop',rod_stop,'force_limit',force_limit, ...
     'balance_gain',balance_gain,'rod_reference',rod_reference, ...
     'plant','full','show_figures',false,'save_figures',false,'save_data',false);
 cfg = common;cfg.equilibrium_model = 'linear';
 linear_study = run_study('feedforward_comparison',cfg);
 cfg.equilibrium_model = 'nonlinear';
 nonlinear_study = run_study('feedforward_comparison',cfg);
 assert(isequal(linear_study.initial_state,nonlinear_study.initial_state));
 assert(isequal(linear_study.design.ell,nonlinear_study.design.ell));

%% Two figures: overlaid state-space trajectories and state histories
 comparison = nonlinear_study;
 comparison.runs = struct('linear_ff',linear_study.runs.state, ...
                          'nonlinear_ff',nonlinear_study.runs.state);
 comparison.plot_comparison = struct( ...
     'modes',{{'linear_ff','nonlinear_ff'}}, ...
     'labels',{{'Linear-reference current-state FF','Nonlinear current-state FF'}}, ...
     'colors',[0.85 0.15 0.1;0.05 0.3 0.85], ...
     'styles',{{'--','-'}}, ...
     'heading',sprintf('Linear vs nonlinear FF | identical gains/ICs | rod reference: %s',rod_reference));
 comparison.figures = [plot_feedforward_comparison(comparison,show_figures), ...
                      plot_reduced_comparison_states(comparison,show_figures)];
 set(comparison.figures(1),'Name','Linear vs nonlinear FF: state space');
 set(comparison.figures(2),'Name','Linear vs nonlinear FF: state histories');

%% Numeric differences (helpful when the curves nearly overlap)
 linear_run = comparison.runs.linear_ff;
 nonlinear_run = comparison.runs.nonlinear_ff;
 common_time = linear_run.t(linear_run.t<=nonlinear_run.t(end));
 comparison.theta_difference_deg = rad2deg(interp1(nonlinear_run.t, ...
     nonlinear_run.X(:,7),common_time)-interp1(linear_run.t,linear_run.X(:,7),common_time));
 comparison.difference_time = common_time;
 comparison.max_theta_difference_deg = max(abs(comparison.theta_difference_deg));
 comparison.metrics = table( ...
     ["Linear-reference FF";"Nonlinear FF"], ...
     [max(abs(rad2deg(linear_run.X(:,7))));max(abs(rad2deg(nonlinear_run.X(:,7))))], ...
     rad2deg([linear_run.X(end,7);nonlinear_run.X(end,7)]), ...
     [linear_run.t(end);nonlinear_run.t(end)], ...
     'VariableNames',{'controller','peak_theta_deg','final_theta_deg','end_time_s'});
 disp(comparison.metrics);
 fprintf('Maximum |theta_nonlinear - theta_linear| = %.7g deg.\n', ...
     comparison.max_theta_difference_deg);
 % Each formulation uses its corresponding linear/nonlinear equilibrium rod
 % reference; the lean target, ICs, gains, limits and full plant are matched.
