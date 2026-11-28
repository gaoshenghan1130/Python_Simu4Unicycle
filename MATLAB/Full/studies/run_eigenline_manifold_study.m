function report = run_eigenline_manifold_study(cfg)
%RUN_EIGENLINE_MANIFOLD_STUDY Supplied zero-eigenvector line in full plant.
% Via run_study('eigenline_manifold',struct('theta0_deg',1.5,'rod0',.02)).
% Initial coordinates are independent; no equilibrium projection is applied.
% No files are saved unless save_figures or save_data is explicitly true.
if nargin<1, cfg=struct(); end
base=struct('speed',1.2,'theta0_deg',1.5,'duration',30,'sample_time',0.01, ...
    'rod0',0.02,'yaw_rate0',0.05,'lean_rate0',0,'rod_rate0',0, ...
    'body0',0,'body_rate0',0,'heading0',0,'initial_state',[], ...
    'Q',[2 2 200 20],'rho',0.01,'Q_long',[1 1 5],'rho_long',0.1, ...
    'force_limit',27.5,'torque_limit',15,'rod_damping',6.5, ...
    'lean_limit_deg',45,'rod_stop',0.4,'body_limit_deg',45, ...
    'show_figures',true,'save_figures',false,'save_data',false, ...
    'output_dir','','parameter_overrides',struct());
assert(isstruct(cfg)&&isscalar(cfg),'cfg must be a scalar struct.');
fields=fieldnames(cfg);
for j=1:numel(fields), assert(isfield(base,fields{j}),'Unknown option: %s',fields{j}); end
fields=fieldnames(base);
for j=1:numel(fields), if ~isfield(cfg,fields{j}), cfg.(fields{j})=base.(fields{j}); end, end
root=fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root,'config'),fullfile(root,'model'),fullfile(root,'analysis','eigenline'));
validateattributes(cfg.theta0_deg,{'numeric'},{'scalar','real','finite'});
for field={'duration','sample_time','force_limit','torque_limit','lean_limit_deg','rod_stop','body_limit_deg'}
    validateattributes(cfg.(field{1}),{'numeric'},{'scalar','real','finite','positive'});
end
validateattributes(cfg.rod_damping,{'numeric'},{'scalar','real','finite','nonnegative'});
p=model_parameters(); p.BR=cfg.rod_damping; p.BP=0;
fields=fieldnames(cfg.parameter_overrides);
for j=1:numel(fields)
    assert(isfield(p,fields{j}),'Unknown model parameter: %s',fields{j});
    p.(fields{j})=cfg.parameter_overrides.(fields{j});
end
d=eigenline_design(cfg.speed,p,cfg.Q,cfg.rho,cfg.Q_long,cfg.rho_long);
limits=[cfg.force_limit;cfg.torque_limit];
x0=d.xe; th=deg2rad(cfg.theta0_deg); om=cfg.yaw_rate0;
x0(1)=cfg.lean_rate0; x0(2)=d.V+om*sin(th); x0(3)=om*cos(th);
x0(4)=cfg.rod_rate0-p.R*x0(1); x0(5)=cfg.body_rate0+om*sin(th);
x0(6)=cfg.heading0; x0(7)=th; x0(9)=cfg.rod0; x0(10)=cfg.body0;
if ~isempty(cfg.initial_state)
    validateattributes(cfg.initial_state,{'numeric'},{'vector','numel',12,'real','finite'});
    x0=cfg.initial_state(:);
end
[r_eq0,~]=eigenline_reference(x0(7),x0(3)/cos(x0(7)),d);
stop_limits=[deg2rad(cfg.lean_limit_deg);cfg.rod_stop;deg2rad(cfg.body_limit_deg)];
assert(all(abs(x0([7 9 10]))<stop_limits),'Initial state exceeds stop limits.');
control=@(t,x)eigenline_control(x,d,limits);
rhs=@(t,x)model_rhs(t,x,control(t,x),p);
times=unique([0:cfg.sample_time:cfg.duration cfg.duration]);
opts=odeset('RelTol',1e-8,'AbsTol',1e-10,'MaxStep',min(.01,cfg.sample_time),'Events',@stop);
[t,X,te,xe,ie]=ode45(rhs,times,x0,opts);
N=numel(t); U=zeros(N,2); Z=zeros(N,4); raw=U; uff=U;
for j=1:N
    [U(j,:),Z(j,:),raw(j,:),uff(j,:)]=eigenline_control(X(j,:)',d,limits);
end
y=X(:,d.idx); projected=y(:,5)*d.v0';
% Euclidean distance uses the stated SI coordinates; z is the actual
% feedback error. Its yaw-anchored projection differs from nearest projection.
nearest=(y*d.v0/(d.v0'*d.v0))*d.v0';
linear_alpha=(d.w'*x0(d.idx))/(d.w'*d.v0);
metrics=struct('completed',abs(t(end)-cfg.duration)<1e-8, ...
    'initial_theta_deg',rad2deg(x0(7)),'initial_rod_m',x0(9), ...
    'initial_sigma3',x0(3),'initial_yaw_rate',x0(3)/cos(x0(7)), ...
    'initial_sheet_rod_error_m',x0(9)-r_eq0, ...
    'end_time',t(end),'max_rod_m',max(abs(X(:,9))), ...
    'max_force_N',max(abs(U(:,1))),'max_torque_Nm',max(abs(U(:,2))), ...
    'initial_error_norm',norm(Z(1,:)),'final_error_norm',norm(Z(end,:)), ...
    'initial_line_distance',norm(y(1,:)-nearest(1,:)), ...
    'final_line_distance',norm(y(end,:)-nearest(end,:)), ...
    'final_theta_deg',rad2deg(X(end,7)), ...
    'final_yaw_rate',X(end,3)/cos(X(end,7)), ...
    'linear_predicted_sigma3',linear_alpha, ...
    'linear_invariant_drift',d.w'*(y(end,:)-y(1,:))', ...
    'max_requested_force_N',max(abs(raw(:,1))), ...
    'max_requested_torque_Nm',max(abs(raw(:,2))));
report=struct('config',cfg,'design',d,'initial_state',x0,'t',t,'X',X,'U',U,'error',Z, ...
    'raw_input',raw,'feedforward',uff,'line_projection',projected, ...
    'nearest_line_projection',nearest,'metrics',metrics, ...
    'event_time',te,'event_state',xe,'event_index',ie);
report.geometry=eigenline_geometry(report);
report.figures=gobjects(0);
if cfg.show_figures || cfg.save_figures
    report.figures=plot_eigenline_manifold(report,cfg.show_figures);
end
if cfg.save_figures || cfg.save_data
    out=cfg.output_dir;
    if isempty(out), out=fullfile(root,'results','eigenline_manifold'); end
    if ~isfolder(out), mkdir(out); end
    if cfg.save_figures
        names={'state_variables','manifold_and_eigenline','transverse_errors'};
        for j=1:numel(report.figures)
            exportgraphics(report.figures(j),fullfile(out,[names{j} '.png']),'Resolution',180);
        end
    end
    if cfg.save_data
        data=rmfield(report,'figures');
        save(fullfile(out,'study.mat'),'data');
        writetable(struct2table(metrics),fullfile(out,'metrics.csv'));
    end
end
fprintf('v0 state order: [sigma1 sigma_r r theta sigma3]; V = %.6g rad/s\n',d.V);
disp(d.v0);
fprintf('Transverse poles: '); disp(d.poles.');
fprintf('Full plant: t=%.3f s, |z| %.4g -> %.4g, theta_final=%.5g deg, yaw_final=%.5g rad/s\n', ...
    t(end),metrics.initial_error_norm,metrics.final_error_norm,metrics.final_theta_deg,metrics.final_yaw_rate);
    function [value,terminal,direction]=stop(~,x)
        value=stop_limits-abs(x([7 9 10])); terminal=ones(3,1); direction=-ones(3,1);
    end
end
