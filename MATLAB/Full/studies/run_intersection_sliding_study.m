function study = run_intersection_sliding_study(cfg)
%RUN_INTERSECTION_SLIDING_STUDY Autonomous fast-normal / slow-point feedback.
if nargin<1,cfg=struct();end
root=fileparts(fileparts(mfilename('fullpath')));addpath(fullfile(root,'config'));
tuned=tuned_controller_gains();
base=struct('speed',1.2,'theta0_deg',1.5,'rod0',0,'yaw_rate0',0, ...
 'lean_rate0',0,'rod_rate0',0,'body0',0,'body_rate0',0,'heading0',0, ...
 'initial_state',[],'rod_damping',6.5,'parameter_overrides',struct(), ...
 'target_theta_deg',0,'position_enable',true,'duration',20,'sample_time',.02, ...
 'Q_surface',[2 2 200 200 1 1 5],'Q_point',[2 2 200 200 1 1 5], ...
 'Q_long',[1 1 5],'rho_long',.1, ...
 'R_surface',[.1 .1],'normal_gain',20,'tangent_gain',1,'curve_gain',tuned.curve, ...
 'target_lean_tolerance_deg',.005, ...
 'force_limit',27.5,'torque_limit',15,'lean_limit_deg',45,'rod_stop',.4, ...
 'body_limit_deg',45,'plot_state_history',true,'show_figures',true, ...
 'save_figures',false,'save_data',false,'output_dir','');
assert(isstruct(cfg)&&isscalar(cfg),'cfg must be a scalar struct.');
fields=fieldnames(cfg);
for j=1:numel(fields),assert(isfield(base,fields{j}),'Unknown option: %s',fields{j});end
fields=fieldnames(base);
for j=1:numel(fields),if ~isfield(cfg,fields{j}),cfg.(fields{j})=base.(fields{j});end,end
for field={'speed','duration','normal_gain','sample_time', ...
 'force_limit','torque_limit','lean_limit_deg','rod_stop','body_limit_deg', ...
 'target_lean_tolerance_deg','rho_long'}
 validateattributes(cfg.(field{1}),{'numeric'},{'scalar','real','finite','positive'});
end
for field={'Q_surface','Q_point'}
 validateattributes(cfg.(field{1}),{'numeric'},{'vector','numel',7,'finite','positive'});
end
for field={'theta0_deg','rod0','yaw_rate0','lean_rate0','rod_rate0','body0', ...
 'body_rate0','heading0','target_theta_deg'}
 validateattributes(cfg.(field{1}),{'numeric'},{'scalar','real','finite'});
end
validateattributes(cfg.Q_long,{'numeric'},{'vector','numel',3,'real','finite','positive'});
validateattributes(cfg.rod_damping,{'numeric'},{'scalar','real','finite','nonnegative'});
validateattributes(cfg.tangent_gain,{'numeric'},{'scalar','real','finite','nonnegative'});
for field={'R_surface'}
 validateattributes(cfg.(field{1}),{'numeric'},{'vector','numel',2,'finite','positive'});
end
addpath(fullfile(root,'config'),fullfile(root,'model'),fullfile(root,'analysis','eigenline'), ...
 fullfile(root,'analysis','feedforward'),fullfile(root,'analysis','intersection_sliding'));
p=model_parameters();p.BR=cfg.rod_damping;p.BP=0;
fields=fieldnames(cfg.parameter_overrides);
for j=1:numel(fields)
 assert(isfield(p,fields{j}),'Unknown physical parameter: %s',fields{j});
 p.(fields{j})=cfg.parameter_overrides.(fields{j});
end
assert(p.BP==0,'This study assumes B_p=0.');
theta=deg2rad(cfg.theta0_deg);omega=cfg.yaw_rate0;V=cfg.speed/p.R;
x0=zeros(12,1);x0(1)=cfg.lean_rate0;x0(2)=V+omega*sin(theta);
x0(3)=omega*cos(theta);x0(4)=cfg.rod_rate0-p.R*x0(1);
x0(5)=cfg.body_rate0+omega*sin(theta);x0(6)=cfg.heading0;
x0(7)=theta;x0(9)=cfg.rod0;x0(10)=cfg.body0;
if ~isempty(cfg.initial_state)
 validateattributes(cfg.initial_state,{'numeric'},{'vector','numel',12,'real','finite'});
 x0=cfg.initial_state(:);
end
stop_limits=[deg2rad(cfg.lean_limit_deg);cfg.rod_stop;deg2rad(cfg.body_limit_deg)];
assert(all(abs(x0([7 9 10]))<stop_limits),'Initial state exceeds stop limits.');
d=intersection_sliding_design(p,cfg,x0);
if ~isempty(cfg.curve_gain)
 validateattributes(cfg.curve_gain,{'numeric'},{'size',[2 7],'real','finite'});
 d.C=cfg.curve_gain;
end
assert(abs(d.theta_e)<stop_limits(1)&&abs(d.r_e)<stop_limits(2), ...
 'The selected curve point is outside the configured state limits.');
assert(abs(d.F_e)<=cfg.force_limit,'The selected point requires more force than force_limit.');
cfg.plant='full';cfg.comparison='feedforward';cfg.include_intersection=true;
cfg.controller_kind='sliding';
opts=odeset('RelTol',1e-8,'AbsTol',1e-10,'MaxStep',min(.01,cfg.sample_time),'Events',@stop);
[t,X,te,xe,ie]=ode45(@rhs,grid(0,cfg.duration),x0,opts);
N=numel(t);U=zeros(N,2);raw=U;equivalent=U;sliding=U;
errors=zeros(N,7);point_error=zeros(N,8);
for j=1:N
 [u,info]=intersection_sliding_control(t(j),X(j,:)',d,cfg);
 U(j,:)=u';raw(j,:)=info.raw';equivalent(j,:)=info.feedforward';
 sliding(j,:)=info.sliding';errors(j,:)=info.error';
 point_error(j,:)=info.point_error';
end
dx=model_rhs(t(end),X(end,:)',U(end,:)',p);
metrics=struct('completed',abs(t(end)-cfg.duration)<1e-8, ...
 'target_theta_deg',cfg.target_theta_deg,'final_theta_deg',rad2deg(X(end,7)), ...
 'final_theta_error_deg',rad2deg(X(end,7)-d.theta_e), ...
 'final_sigma3',X(end,3),'target_sigma3',d.ye(5), ...
 'final_rod_m',X(end,9),'target_rod_m',d.r_e, ...
 'final_curve_error_m',errors(end,3),'final_plane_residual',errors(end,4), ...
 'final_point_error_inf',norm(point_error(end,:),inf), ...
 'final_shape_rate_inf',norm(dx([1:5 7 9 10]),inf), ...
 'peak_force_N',max(abs(U(:,1))),'peak_torque_Nm',max(abs(U(:,2))), ...
 'peak_pitch_deg',max(abs(rad2deg(X(:,10)))), ...
 'peak_rod_m',max(abs(X(:,9))), ...
 'saturation_fraction',mean(any(abs(raw)>[cfg.force_limit cfg.torque_limit]+1e-9,2)));
metrics.target_reached=metrics.completed&&abs(metrics.final_theta_error_deg)<cfg.target_lean_tolerance_deg ...
 &&abs(metrics.final_plane_residual)<1e-6&&metrics.final_point_error_inf<1e-5;
run=struct('t',t,'X',X,'U',U,'raw_input',raw,'feedforward',equivalent, ...
 'error',errors,'sliding',sliding,'point_error',point_error,'event_time',te,'event_state',xe,'event_index',ie);
study=struct('config',cfg,'design',d,'initial_state',x0, ...
 'runs',struct('intersection',run),'metrics',metrics,'figures',gobjects(0));
if cfg.show_figures||cfg.save_figures
 study.figures=plot_feedforward_comparison(study,cfg.show_figures);
 if cfg.plot_state_history,study.figures(2)=plot_reduced_comparison_states(study,cfg.show_figures);end
end
if cfg.save_figures||cfg.save_data
 out=cfg.output_dir;if isempty(out),out=fullfile(root,'results','intersection_sliding');end
 if ~isfolder(out),mkdir(out);end
 if cfg.save_figures
  names={'intersection_sliding','intersection_sliding_states'};
  for j=1:numel(study.figures),exportgraphics(study.figures(j),fullfile(out,[names{j} '.png']),'Resolution',160);end
 end
 if cfg.save_data,data=rmfield(study,'figures');save(fullfile(out,'study.mat'),'data');end
end
disp(metrics);
    function times=grid(a,b)
     times=unique([a:cfg.sample_time:b b]);
    end
    function dx=rhs(t,x)
     u=intersection_sliding_control(t,x,d,cfg);
     dx=model_rhs(t,x,u,p);
    end
    function [value,terminal,direction]=stop(~,x)
     value=stop_limits-abs(x([7 9 10]));terminal=ones(3,1);direction=-ones(3,1);
    end
end
