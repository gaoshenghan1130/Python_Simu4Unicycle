% Nonlinear current-state force FF + CURRENT-STATE equilibrium rod reference.
% Gain is redesigned for this feedback structure; existing scripts are unchanged.

%% Adjustable parameters
 theta0_deg = 1.5;       % Initial lean angle [deg] -- change here
 duration = 20;         % Simulation duration [s]
 speed = 1.2;           % phi_dot(0) = speed/R [rad/s]
 target_theta_deg = 0;
 rod_stop = 0.4;        % Simulation rod limit +/- rod_stop [m]
 Q_error = [2 2 20 20]; % Weights: sigma1, sigma_r, r-r_des, eta*(theta-theta_e)
 rho_force = 0.1;       % Force effort weight (LQR R)
 show_figures = true;

%% Initial state: only theta and phi_dot are nonzero
 full_root = fileparts(fileparts(mfilename('fullpath')));
 addpath(full_root,fullfile(full_root,'config'));
 p = model_parameters();
 x0 = zeros(12,1);
 x0(2) = speed/p.R;
 x0(7) = deg2rad(theta0_deg);
 cfg = struct('theta0_deg',theta0_deg,'initial_state',x0, ...
     'rod0',0,'yaw_rate0',0,'speed',speed,'theta_target_deg',target_theta_deg, ...
     'rod_stop',rod_stop,'plant','full','equilibrium_model','nonlinear', ...
     'rod_reference','state','balance_gain',[], ...
     'show_figures',false,'save_figures',false,'save_data',false,'duration',.001);

%% Offline LQR design using the moving rod-reference error coordinates
 captured = evalc('seed = run_study(''feedforward_comparison'',cfg);'); %#ok<NASGU>
 current_rod_design = balance_current_rod_design(seed.design,Q_error,rho_force);
 balance_gain = current_rod_design.gain;
 cfg.balance_gain = balance_gain;
 cfg.duration = duration;
 captured = evalc('study = run_study(''feedforward_comparison'',cfg);'); %#ok<NASGU>
 study.current_rod_design = current_rod_design;
 assert(isequal(study.initial_state,x0));
 assert(isequal(study.design.ell,balance_gain));

%% Two figures: state-space trajectory and state/input histories
 study.figures = [plot_feedforward_comparison(study,show_figures,{'state'}), ...
                  plot_reduced_comparison_states(study,show_figures,{'state'})];
 set(study.figures(1),'Name','Nonlinear FF + current rod reference: state space');
 set(study.figures(2),'Name','Nonlinear FF + current rod reference: state histories');
 disp('Redesigned gain [ell1 ell2 ell3 ell4]:');disp(balance_gain);
 disp('Reduced-design poles (not a full nonlinear ROA certificate):');
 disp(current_rod_design.poles.');
 disp(study.metrics(study.metrics.mode=="state",:));
 % Implemented force:
 % F = nonlinear_FF(theta,Omega,r) - ell1*sigma1 - ell2*sigma_r
 %     - ell3*(r-R(theta,Omega)) - eta*ell4*(theta-theta_e).
 % No switching, boundary-layer term, or runtime input inversion is used.
