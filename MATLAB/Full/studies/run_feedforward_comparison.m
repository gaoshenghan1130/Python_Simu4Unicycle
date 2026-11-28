function study = run_feedforward_comparison(cfg)
%RUN_FEEDFORWARD_COMPARISON Fixed versus current-state equilibrium references.
% fixed: mr*(g*theta_e+R*V*Omega_e).
% state: force FF uses current theta/sigma3 (or yaw_rate if selected).
% Both modes retain the same fixed rod and lean targets.
% comparison='reduced_eigenline': affine eigenline versus fixed-target LQR.
% Default: one state-space comparison figure, no file output.
if nargin<1,cfg=struct();end
root=fileparts(fileparts(mfilename('fullpath')));addpath(fullfile(root,'config'));
tuned=tuned_controller_gains();
use_default_gain=~isfield(cfg,'balance_gain');
use_default_equilibrium_model=~isfield(cfg,'equilibrium_model');
base=struct('speed',1.2,'theta0_deg',1.5,'rod0',0,'yaw_rate0',0, ...
 'lean_rate0',0,'rod_rate0',0,'body0',0,'body_rate0',0,'heading0',0, ...
 'initial_state',[],'theta_target_deg',0,'duration',20,'sample_time',.01, ...
 'rod_damping',6.5,'parameter_overrides',struct(), ...
 'balance_gain',tuned.balance,'Q_balance',[2 2 20 20 1],'rho_force',.1,'Q_long',[1 1 5],'rho_long',.1, ...
 'force_limit',27.5,'torque_limit',15,'lean_limit_deg',45,'rod_stop',.4, ...
 'body_limit_deg',45,'plant','full','current_rate','sigma3', ...
 'equilibrium_model','nonlinear','rod_reference','fixed','track_rod_reference_rate',false,'theta_cubic_gain',0, ...
 'comparison','feedforward','Q_eigenline',[2 2 200 20],'rho_eigenline',.01, ...
 'include_intersection',false,'Q_intersection',[2 2 20],'rho_intersection',.1, ...
 'plot_state_history',true, ...
 'show_figures',true,'save_figures',false,'save_data',false,'output_dir','');
f=fieldnames(cfg);for j=1:numel(f),assert(isfield(base,f{j}),'Unknown option: %s',f{j});end
f=fieldnames(base);for j=1:numel(f),if ~isfield(cfg,f{j}),cfg.(f{j})=base.(f{j});end,end
if use_default_gain&&(strcmp(cfg.comparison,'reduced_eigenline')||cfg.include_intersection)
 cfg.balance_gain=[]; % Other controller studies retain their own LQR design.
end
if use_default_equilibrium_model&&(strcmp(cfg.plant,'linear') ...
 ||~strcmp(cfg.comparison,'feedforward')||cfg.include_intersection)
 cfg.equilibrium_model='linear';
end
assert(ismember(cfg.equilibrium_model,{'linear','nonlinear'}),'Unknown equilibrium_model.');
assert(ismember(cfg.rod_reference,{'fixed','state'}),'Unknown rod_reference.');
validateattributes(cfg.track_rod_reference_rate,{'logical'},{'scalar'});
validateattributes(cfg.theta_cubic_gain,{'numeric'},{'real','finite','scalar'});
if cfg.theta_cubic_gain~=0
 assert(strcmp(cfg.comparison,'feedforward')&&~cfg.include_intersection, ...
  'Cubic theta feedback is only supported in the balancing FF study.');
end
if cfg.track_rod_reference_rate
 assert(strcmp(cfg.rod_reference,'state')&&strcmp(cfg.equilibrium_model,'nonlinear') ...
  &&strcmp(cfg.plant,'full'),'Rod-rate tracking requires nonlinear current rod reference in the full plant.');
end
if strcmp(cfg.equilibrium_model,'nonlinear')
 assert(strcmp(cfg.plant,'full')&&strcmp(cfg.comparison,'feedforward') ...
  &&~cfg.include_intersection,'Nonlinear FF requires the full-model feedforward study.');
end
addpath(fullfile(root,'config'),fullfile(root,'model'), ...
 fullfile(root,'analysis','eigenline'),fullfile(root,'analysis','feedforward'));
assert(ismember(cfg.comparison,{'feedforward','reduced_eigenline'}),'Unknown comparison.');
assert(~cfg.include_intersection||strcmp(cfg.comparison,'feedforward'),'Choose one experiment.');
assert(ismember(cfg.plant,{'full','linear'}),'plant must be full or linear.');
assert(ismember(cfg.current_rate,{'sigma3','yaw_rate'}),'current_rate must be sigma3 or yaw_rate.');
for field={'speed','duration','sample_time','rho_force','rho_long','torque_limit','lean_limit_deg','body_limit_deg'}
 validateattributes(cfg.(field{1}),{'numeric'},{'real','finite','scalar','positive'});
end
validateattributes(cfg.force_limit,{'numeric'},{'real','scalar','positive','nonnan'});
validateattributes(cfg.rod_stop,{'numeric'},{'real','scalar','positive','nonnan'});
for field={'theta0_deg','rod0','yaw_rate0','lean_rate0','rod_rate0','body0','body_rate0','heading0','theta_target_deg'}
 validateattributes(cfg.(field{1}),{'numeric'},{'real','finite','scalar'});
end
validateattributes(cfg.rod_damping,{'numeric'},{'real','finite','scalar','nonnegative'});
validateattributes(cfg.Q_balance,{'numeric'},{'vector','numel',5,'finite','real','positive'});
validateattributes(cfg.Q_long,{'numeric'},{'vector','numel',3,'finite','real','positive'});
validateattributes(cfg.Q_intersection,{'numeric'},{'vector','numel',3,'finite','real','positive'});
validateattributes(cfg.rho_intersection,{'numeric'},{'scalar','finite','real','positive'});
p=model_parameters();p.BR=cfg.rod_damping;p.BP=0;
f=fieldnames(cfg.parameter_overrides);
for j=1:numel(f),assert(isfield(p,f{j}),'Unknown physical parameter: %s',f{j});p.(f{j})=cfg.parameter_overrides.(f{j});end
th=deg2rad(cfg.theta0_deg);om=cfg.yaw_rate0;V=cfg.speed/p.R;
x0=zeros(12,1);x0(1)=cfg.lean_rate0;x0(2)=V+om*sin(th);x0(3)=om*cos(th);
x0(4)=cfg.rod_rate0-p.R*x0(1);x0(5)=cfg.body_rate0+om*sin(th);
x0(6)=cfg.heading0;x0(7)=th;x0(9)=cfg.rod0;x0(10)=cfg.body0;
if strcmp(cfg.plant,'linear'),x0(2)=V;x0(3)=om;x0(5)=cfg.body_rate0;end
if ~isempty(cfg.initial_state)
 validateattributes(cfg.initial_state,{'numeric'},{'vector','numel',12,'real','finite'});x0=cfg.initial_state(:);
end
stop_limits=[deg2rad(cfg.lean_limit_deg);cfg.rod_stop;deg2rad(cfg.body_limit_deg)];
assert(all(abs(x0([7 9 10]))<stop_limits),'Initial state exceeds stop limits.');
d=balance_feedforward_design(p,cfg,x0);
if ~isempty(cfg.balance_gain)
 validateattributes(cfg.balance_gain,{'numeric'},{'size',[1 4],'real','finite'});
 d.ell=cfg.balance_gain;
end
d=balance_feedforward_diagnostics(d,cfg);
runs=struct();modes={'fixed','state'};
if strcmp(cfg.comparison,'reduced_eigenline'),modes={'eigenline','fixed'};end
if cfg.include_intersection,modes={'intersection'};end
rows=cell(1,numel(modes));
for k=1:numel(modes)
 mode=modes{k};
 opts=odeset('RelTol',1e-8,'AbsTol',1e-10,'MaxStep',min(.01,cfg.sample_time),'Events',@stop);
 times=unique([0:cfg.sample_time:cfg.duration cfg.duration]);
 [t,X,te,xe,ie]=ode45(@rhs,times,x0,opts);
 U=zeros(numel(t),2);raw=U;ff=U;Z=zeros(numel(t),4);
 for j=1:numel(t),[U(j,:),raw(j,:),ff(j,:),Z(j,:)]=balance_feedforward_control(X(j,:)',d,mode,cfg);end
 yaw=X(:,3)./cos(X(:,7));if strcmp(cfg.plant,'linear'),yaw=X(:,3);end
 if strcmp(cfg.plant,'full')
  r_sheet=eigenline_reference(X(:,7),yaw,d);
 else
  r_sheet=(d.GT*X(:,7)+d.H*d.V*X(:,3))/(p.g*p.mr);
 end
 tail=t>=max(0,t(end)-5);dx=rhs(t(end),X(end,:)');
 row=struct('mode',string(mode),'completed',abs(t(end)-cfg.duration)<1e-8, ...
  'end_time_s',t(end),'peak_rod_cm',100*max(abs(X(:,9))),'peak_force_N',max(abs(U(:,1))), ...
  'peak_torque_Nm',max(abs(U(:,2))),'peak_lean_deg',max(abs(rad2deg(X(:,7)))), ...
  'final_lean_deg',rad2deg(X(end,7)),'final_yaw_rad_s',yaw(end),'final_rod_cm',100*X(end,9), ...
  'final_force_N',U(end,1),'final_lean_error_deg',rad2deg(X(end,7)-d.theta_e), ...
  'final_rod_error_mm',1000*(X(end,9)-d.r_e),'final_error_norm',norm(Z(end,:)), ...
  'final_sheet_error_mm',1000*(X(end,9)-r_sheet(end)), ...
  'max_invariant_drift',max(abs(X(:,3)+d.kappa*X(:,7)-d.C0)), ...
  'invariant_drift',X(end,3)+d.kappa*X(end,7)-d.C0, ...
  'final_shape_rate_norm',norm(dx([1:5 7 9 10]),inf), ...
  'tail_lean_span_deg',rad2deg(max(X(tail,7))-min(X(tail,7))), ...
  'saturation_fraction',mean(any(abs(raw)>[cfg.force_limit cfg.torque_limit]+1e-9,2)));
 if strcmp(mode,'intersection')
  % There is no prescribed theta_e/r_e point for this curve target.
  row.final_lean_error_deg=NaN;row.final_rod_error_mm=NaN;
 end
 rows{k}=row;
 runs.(mode)=struct('t',t,'X',X,'U',U,'raw_input',raw,'feedforward',ff,'error',Z, ...
  'reference_rod',X(:,9)-Z(:,3),'event_time',te,'event_state',xe,'event_index',ie);
end
study=struct('config',cfg,'design',d,'initial_state',x0,'runs',runs, ...
 'metrics',struct2table([rows{:}]),'figures',gobjects(0));
if cfg.show_figures||cfg.save_figures
 study.figures=plot_feedforward_comparison(study,cfg.show_figures);
 if (strcmp(cfg.comparison,'reduced_eigenline')||cfg.include_intersection)&&cfg.plot_state_history
  study.figures(2)=plot_reduced_comparison_states(study,cfg.show_figures);
 end
end
if cfg.save_figures||cfg.save_data
 out=cfg.output_dir;
 if isempty(out)
  name='feedforward_comparison';if cfg.include_intersection,name='intersection_manifold';end
  if strcmp(cfg.comparison,'reduced_eigenline'),name='eigenline_reduced_comparison';end
  out=fullfile(root,'results',name);
 end
 if ~isfolder(out),mkdir(out);end
 if cfg.save_figures
  names={'feedforward_comparison','state_histories'};
  if strcmp(cfg.comparison,'reduced_eigenline'),names{1}='eigenline_reduced_comparison';end
  if cfg.include_intersection,names{1}='intersection_manifold';end
  for j=1:numel(study.figures)
   exportgraphics(study.figures(j),fullfile(out,[names{j} '.png']),'Resolution',160);
  end
 end
 if cfg.save_data,data=rmfield(study,'figures');save(fullfile(out,'study.mat'),'data');writetable(study.metrics,fullfile(out,'metrics.csv'));end
end
if cfg.include_intersection
 fprintf('Equilibrium-sheet feedback K = ');disp(d.sheet.K);
 fprintf('Sheet-transverse poles: ');disp(d.sheet.poles.');
else
 fprintf('Balancing ell = ');disp(d.ell);
 if strcmp(cfg.comparison,'reduced_eigenline')
  fprintf('Matched-target eigenline K = ');disp(d.eigenline.K);
  fprintf('Matched-target eigenline poles: ');disp(d.eigenline.poles.');
 end
 fprintf('Reduced design poles (not full nonlinear target poles), fixed FF: ');disp(d.fixed_poles.');
 if strcmp(cfg.comparison,'feedforward')
  fprintf('Reduced design poles, current-state FF: ');disp(d.state_poles.');
 end
end
disp(study.metrics);
    function dx=rhs(t,x)
     u=balance_feedforward_control(x,d,mode,cfg);
     if strcmp(cfg.plant,'full'),dx=model_rhs(t,x,u,p);
     else
      dx=d.A*(x-d.xe)+d.B*(u-d.ue);
      dx(8)=dx(8)+d.V;dx(11)=dx(11)+cfg.speed;
     end
    end
    function [value,terminal,direction]=stop(~,x)
     value=stop_limits-abs(x([7 9 10]));terminal=ones(3,1);direction=-ones(3,1);
    end
end
