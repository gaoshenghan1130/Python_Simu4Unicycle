% Compare fixed-target and current-state equilibrium rod references.
% Both use nonlinear current-state force feedforward in the full plant.

%% Adjustable parameters
 theta0_deg = 3.0;       % Initial lean [deg] -- change here
 duration = 20;          % Simulation duration [s]
 speed = 1.2;            % Initial forward speed [m/s]
 target_theta_deg = 0;
 rod_stop = 0.4;         % Simulation rod limit +/- rod_stop [m]
 force_limit = Inf;      % No force saturation
 gain_mode = 'separate'; % 'separate' or 'shared_fixed'
 fixed_rod_gain = [-19.056143117255864,44.218991666780859, ...
                   664.66173868408646,-69.083084357440868];
 Q_error = [2 2 20 20];
 rho_force = 0.1;
 show_figures = true;

%% All initial states zero except theta and phi_dot
 full_root = fileparts(fileparts(mfilename('fullpath')));
 addpath(full_root,fullfile(full_root,'config'));
 p = model_parameters();
 x0 = zeros(12,1);
 x0(2) = speed/p.R;
 x0(7) = deg2rad(theta0_deg);
 cfg = struct('initial_state',x0,'theta0_deg',theta0_deg, ...
     'rod0',0,'yaw_rate0',0,'duration',duration,'speed',speed, ...
     'theta_target_deg',target_theta_deg,'rod_stop',rod_stop,'force_limit',force_limit, ...
     'plant','full','equilibrium_model','nonlinear','rod_reference','fixed', ...
     'balance_gain',fixed_rod_gain,'show_figures',false, ...
     'save_figures',false,'save_data',false);
 captured = evalc('fixed_rod_study = run_study(''feedforward_comparison'',cfg);'); %#ok<NASGU>
 current_rod_design = balance_current_rod_design(fixed_rod_study.design,Q_error,rho_force);
 switch gain_mode
     case 'separate'
         current_rod_gain = current_rod_design.gain;
         gain_label = 'separately designed gains';
     case 'shared_fixed'
         current_rod_gain = fixed_rod_gain;
         gain_label = 'same fixed-rod gain (current-rod case may be unstable)';
     otherwise
         error('gain_mode must be separate or shared_fixed.');
 end
 cfg.rod_reference = 'state';
 cfg.balance_gain = current_rod_gain;
 captured = evalc('current_rod_study = run_study(''feedforward_comparison'',cfg);'); %#ok<NASGU>
 assert(isequal(fixed_rod_study.initial_state,x0));
 assert(isequal(current_rod_study.initial_state,x0));

%% Only two figures; no files saved
 comparison = current_rod_study;
 comparison.current_rod_design = current_rod_design;
 comparison.fixed_rod_gain = fixed_rod_gain;
 comparison.current_rod_gain = current_rod_gain;
 comparison.gain_mode = gain_mode;
 comparison.runs = struct('target_rod',fixed_rod_study.runs.state, ...
                          'current_rod',current_rod_study.runs.state);
 comparison.runs.target_rod.rod_reference_kind = 'fixed';
 comparison.runs.current_rod.rod_reference_kind = 'state';
 comparison.plot_comparison = struct( ...
     'modes',{{'target_rod','current_rod'}}, ...
     'labels',{{'Fixed-target rod reference','Current-state rod reference'}}, ...
     'colors',[0.85 0.15 0.1;0.05 0.3 0.85], ...
     'styles',{{'-','-'}}, ...
     'heading',sprintf('Nonlinear current-state FF | fixed vs current rod | %s',gain_label));
 comparison.figures = [plot_feedforward_comparison(comparison,show_figures), ...
                      plot_reduced_comparison_states(comparison,show_figures)];
 set(comparison.figures(1),'Name','Fixed vs current rod reference: state space');
 set(comparison.figures(2),'Name','Fixed vs current rod reference: state histories');

%% Peaks include the initial lean; early stops are reported explicitly
 modes = comparison.plot_comparison.modes;
 peak_theta_deg = zeros(2,1); final_theta_deg = zeros(2,1);
 peak_rod_m = zeros(2,1); end_time_s = zeros(2,1);
 for k = 1:2
     result = comparison.runs.(modes{k});
     peak_theta_deg(k) = max(abs(rad2deg(result.X(:,7))));
     final_theta_deg(k) = rad2deg(result.X(end,7));
     peak_rod_m(k) = max(abs(result.X(:,9)));
     end_time_s(k) = result.t(end);
 end
 completed = end_time_s >= duration-1e-8;
 comparison.metrics = table(string(comparison.plot_comparison.labels(:)), ...
     peak_theta_deg,final_theta_deg,peak_rod_m,end_time_s,completed, ...
     'VariableNames',{'controller','peak_theta_deg','final_theta_deg', ...
                      'peak_rod_m','end_time_s','completed'});
 disp(comparison.metrics);
 disp('Fixed-target rod gain:');disp(fixed_rod_gain);
 disp('Current-state rod gain:');disp(current_rod_gain);
 % F = nonlinear_FF(theta,Omega,r) - ell1*sigma1 - ell2*sigma_r
 %     - ell3*(r-r_des) - eta*ell4*(theta-theta_e).
 % Fixed: r_des = R(theta_e,Omega_e). Current: r_des = R(theta,Omega).
 % Changing r_des changes the feedback structure; shared_fixed isolates this
 % change, while separate uses an LQR redesign for the current-rod errors.
