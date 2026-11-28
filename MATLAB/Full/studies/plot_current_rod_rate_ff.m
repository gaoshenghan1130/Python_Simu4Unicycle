% Current force FF + current rod reference, with/without rod-reference rate.
% Full nonlinear plant; rate reference comes from the nonlinear reduced model.

%% Adjustable parameters
 theta0_deg = 1.5;       % Initial lean [deg] -- change here
 duration = 20;
 speed = 1.2;            % Initial forward speed [m/s]
 target_theta_deg = 0;
 rod_stop = 0.4;         % Simulation rod limit [m]
 force_limit = Inf;      % No force saturation
 Q_error = [2 2 20 20]; % Baseline error weights
 rho_force = 0.1;
 Q_rate_error = [2 2 20 20]; % New error weights; retune here
 rho_rate_force = 0.1;
 show_figures = true;

%% Only theta and phi_dot initially nonzero; no automatic file output
 full_root = fileparts(fileparts(mfilename('fullpath')));
 addpath(full_root,fullfile(full_root,'config'));
 p = model_parameters();x0 = zeros(12,1);
 x0(2) = speed/p.R;x0(7) = deg2rad(theta0_deg);
 cfg = struct('initial_state',x0,'theta0_deg',theta0_deg, ...
     'duration',.001,'speed',speed,'theta_target_deg',target_theta_deg, ...
     'rod_stop',rod_stop,'force_limit',force_limit,'plant','full', ...
     'equilibrium_model','nonlinear','rod_reference','state', ...
     'balance_gain',[],'show_figures',false,'save_figures',false,'save_data',false);
 captured = evalc('seed = run_study(''feedforward_comparison'',cfg);'); %#ok<NASGU>
 baseline_design = balance_current_rod_design(seed.design,Q_error,rho_force);
 rate_design = balance_current_rod_design(seed.design,Q_rate_error,rho_rate_force,true);
 cfg.duration = duration;cfg.balance_gain = baseline_design.gain;
 captured = evalc('baseline_study = run_study(''feedforward_comparison'',cfg);'); %#ok<NASGU>
 cfg.track_rod_reference_rate = true;cfg.balance_gain = rate_design.gain;
 captured = evalc('rate_study = run_study(''feedforward_comparison'',cfg);'); %#ok<NASGU>
 assert(isequal(baseline_study.initial_state,x0)&&isequal(rate_study.initial_state,x0));

%% Two overlaid figures, both curves solid
 comparison = rate_study;
 comparison.baseline_design = baseline_design;comparison.rate_design = rate_design;
 comparison.runs = struct('current_rod',baseline_study.runs.state, ...
                          'current_rod_rate',rate_study.runs.state);
 comparison.plot_comparison = struct( ...
     'modes',{{'current_rod','current_rod_rate'}}, ...
     'labels',{{'Current FF + current rod','Current FF + current rod + reference rate'}}, ...
     'colors',[0.85 0.15 0.1;0.05 0.3 0.85],'styles',{{'-','-'}}, ...
     'heading','Current rod: without vs with nonlinear reference-rate tracking | redesigned gains');
 comparison.figures = [plot_feedforward_comparison(comparison,show_figures), ...
                      plot_reduced_comparison_states(comparison,show_figures)];
 set(comparison.figures(1),'Name','Current rod reference-rate comparison: state space');
 set(comparison.figures(2),'Name','Current rod reference-rate comparison: state histories');
 % Show actual and desired rod rates on the existing sigma_r panel.
 tl = findobj(comparison.figures(2),'Type','tiledlayout');
 axes_list = findobj(tl,'Type','axes');
 rate_axis = axes_list(arrayfun(@(a) a.Layout.Tile==4,axes_list));
 cla(rate_axis);hold(rate_axis,'on');grid(rate_axis,'on');
 ylabel(rate_axis,'Rod velocity (m/s)');xlabel(rate_axis,'t (s)');
 modes = comparison.plot_comparison.modes;
 for k = 1:2
     q = comparison.runs.(modes{k});rdot_ref = zeros(size(q.t));
     for j = 1:numel(q.t)
         [~,rdot_ref(j)] = balance_rod_reference_rate(q.X(j,:)',comparison.design);
     end
     q.reference_rod_rate = rdot_ref;comparison.runs.(modes{k}) = q;
     plot(rate_axis,q.t,q.X(:,4)+p.R*q.X(:,1),'-', ...
         'Color',comparison.plot_comparison.colors(k,:),'LineWidth',1.4, ...
         'DisplayName',sprintf('%s: dr/dt',comparison.plot_comparison.labels{k}));
     if k==2
         plot(rate_axis,q.t,rdot_ref,':','Color',comparison.plot_comparison.colors(k,:), ...
             'DisplayName','New controller: dr_{des}/dt');
     end
 end
 legend(rate_axis,'Location','best','FontSize',7);
 metrics = [baseline_study.metrics(baseline_study.metrics.mode=="state",:); ...
            rate_study.metrics(rate_study.metrics.mode=="state",:)];
 metrics.mode = string(comparison.plot_comparison.labels(:));
 comparison.metrics = metrics;
 disp(metrics(:,{'mode','completed','peak_lean_deg','final_lean_deg','peak_force_N','peak_rod_cm','end_time_s'}));
 disp('Baseline gain:');disp(baseline_design.gain);
 disp('Reference-rate gain:');disp(rate_design.gain);
 % Baseline F=Fff-l1*sigma1-l2*sigma_r-l3*(r-R(theta,sigma3))-eta*l4*(theta-theta_e).
 % New      F=Fff-l1*sigma1-l2*(sigma_r+Rwheel*sigma1-dR/dt)
 %              -l3*(r-R(theta,sigma3))-eta*l4*(theta-theta_e).
 % dR/dt=R_theta*sigma1+R_sigma3*sigma3_dot_reduced (nonlinear).
 % Both use exact nonlinear equilibrium references and the same force FF.
 % The full plant has gamma/speed dynamics; the derivative's reduced-model
 % assumptions are approximate during transients. No force algebraic loop.
