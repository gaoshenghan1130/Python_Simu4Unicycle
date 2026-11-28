function study = run_eigenline_lqr_comparison(cfg)
%RUN_EIGENLINE_LQR_COMPARISON Current eigenline vs supplied full-model LQR.
% Same nonlinear plant, speed, initial state, limits, solver, and duration.
% Preserve each design's original weights; this is a controller comparison,
% not a claim that the two different LQR objectives have equal costs.
if nargin<1,cfg=struct();end
base=struct('speed',1.2,'theta0_deg',1.5,'duration',30,'sample_time',.01, ...
 'damping_values',6.5,'include_pure_lean',false,'target_mode','upright', ...
 'show_figures',true,'save_figures',false,'save_data',false,'output_dir','', ...
 'plot_style','state_space');
f=fieldnames(cfg);for j=1:numel(f),assert(isfield(base,f{j}),'Unknown option: %s',f{j});end
f=fieldnames(base);for j=1:numel(f),if ~isfield(cfg,f{j}),cfg.(f{j})=base.(f{j});end,end
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root,fullfile(root,'config'),fullfile(root,'model'), ...
 fullfile(root,'analysis','eigenline'),fullfile(root,'analysis','lqr_comparison'));
validateattributes(cfg.speed,{'numeric'},{'scalar','positive','finite','real'});
validateattributes(cfg.theta0_deg,{'numeric'},{'scalar','finite','real'});
validateattributes(cfg.duration,{'numeric'},{'scalar','positive','finite','real'});
validateattributes(cfg.sample_time,{'numeric'},{'scalar','positive','finite','real'});
validateattributes(cfg.damping_values,{'numeric'},{'vector','nonnegative','finite','real','nonempty'});
limits=[27.5;15]; cases={};rows={};
for damping=cfg.damping_values(:)'
 scenarios={'off_equilibrium'};
 if cfg.include_pure_lean && damping==cfg.damping_values(1),scenarios{end+1}='pure_lean';end
 for scenario=scenarios
  c=struct('speed',cfg.speed,'theta0_deg',cfg.theta0_deg, ...
    'duration',cfg.duration,'sample_time',cfg.sample_time, ...
    'show_figures',false,'rod_damping',damping);
  if strcmp(scenario{1},'pure_lean'),c.rod0=0;c.yaw_rate0=0;end
  eigen=run_study('eigenline_manifold',c);
  d=eigen.design;p=d.p;x0=eigen.initial_state;
  full=full_turning_lqr_design(d,x0,cfg.target_mode);
  ode_options=odeset('RelTol',1e-8,'AbsTol',1e-10,'MaxStep',min(.01,cfg.sample_time),'Events',@stop);
  times=unique([0:cfg.sample_time:cfg.duration cfg.duration]);
  [t,X,te,xe,ie]=ode45(@(t,x)model_rhs(t,x,full_control(t,x,full),p),times,x0,ode_options);
  U=zeros(numel(t),2);raw=U;
  for j=1:numel(t),[U(j,:),raw(j,:)]=full_control(t(j),X(j,:)',full);end
  other=struct('t',t,'X',X,'U',U,'raw_input',raw,'event_time',te,'event_state',xe,'event_index',ie);
  pair=struct('scenario',scenario{1},'damping',damping,'eigenline',eigen,'full_lqr',other,'full_design',full);
  cases{end+1}=pair; %#ok<AGROW>
  for method={'eigenline','full_lqr'}
   r=pair.(method{1});row=metrics(r,full,d,scenario{1},damping,method{1});
   rows{end+1}=row; %#ok<AGROW>
  end
 end
end
study=struct('config',cfg,'cases',{cases},'metrics',struct2table([rows{:}]),'figures',gobjects(0));
if cfg.show_figures||cfg.save_figures
 if strcmp(cfg.plot_style,'state_space')
  study.figures=plot_eigenline_lqr_state_space(study,cfg.show_figures);
 elseif strcmp(cfg.plot_style,'time')
  study.figures=plot_eigenline_lqr_comparison(study,cfg.show_figures);
 else
  error('plot_style must be state_space or time.');
 end
end
if cfg.save_data||cfg.save_figures
 out=cfg.output_dir;if isempty(out),out=fullfile(root,'results','eigenline_lqr_comparison');end
 if ~isfolder(out),mkdir(out);end
 if cfg.save_data
  writetable(study.metrics,fullfile(out,'metrics.csv'));
  data=rmfield(study,'figures');save(fullfile(out,'study.mat'),'data');
 end
 if cfg.save_figures
  for j=1:numel(study.figures),exportgraphics(study.figures(j),fullfile(out,sprintf('comparison_%d.png',j)),'Resolution',160);end
 end
end
disp(study.metrics);
    function [u,raw]=full_control(t,x,design)
        e=x(design.idx)-design.xe(design.idx)-t*design.rate(design.idx);
        e(6)=atan2(sin(e(6)),cos(e(6)));
        raw=design.ue-design.K*e;u=max(-limits,min(limits,raw));
    end
    function [value,terminal,direction]=stop(~,x)
        value=[pi/4;.4;pi/4]-abs(x([7 9 10]));terminal=ones(3,1);direction=-ones(3,1);
    end
    function row=metrics(r,full,d,scenario,damping,method)
        X=r.X;t=r.t;U=r.U;p=d.p;
        target=full.xe(full.idx)'+t*full.rate(full.idx)';
        e=X(:,full.idx)-target;e(:,6)=atan2(sin(e(:,6)),cos(e(:,6)));
        input_error=U-full.ue';
        cost=sum((e*full.Q).*e,2)+sum((input_error*full.Ru).*input_error,2);
        speed=p.R*(X(:,2)-X(:,3).*tan(X(:,7)));yaw=X(:,3)./cos(X(:,7));
        tail=t>=max(0,t(end)-5);z=X(:,d.idx)*d.E';
        dx=model_rhs(t(end),X(end,:)',U(end,:)',p);
        row=struct('scenario',string(scenario),'BR',damping,'controller',string(method), ...
         'completed',abs(t(end)-cfg.duration)<1e-8,'end_time_s',t(end), ...
         'peak_rod_cm',100*max(abs(X(:,9))),'peak_force_N',max(abs(U(:,1))), ...
         'peak_torque_Nm',max(abs(U(:,2))),'peak_lean_deg',max(abs(rad2deg(X(:,7)))), ...
         'final_lean_deg',rad2deg(X(end,7)),'final_yaw_rad_s',yaw(end), ...
         'target_lean_deg',rad2deg(full.xe(7)),'target_yaw_rad_s',full.omega, ...
         'final_rod_error_mm',1000*(X(end,9)-full.xe(9)), ...
         'final_lean_error_deg',rad2deg(X(end,7)-full.xe(7)), ...
         'final_yaw_error_rad_s',yaw(end)-full.omega, ...
         'final_heading_phase_error_deg',rad2deg(e(end,6)), ...
         'final_shape_error_norm',norm(e(end,[1:5 7:9])), ...
         'final_eigenline_error_norm',norm(z(end,:)), ...
         'final_shape_rate_norm',norm(dx([1:5 7 9 10]),inf), ...
         'speed_error_max_m_s',max(abs(speed-cfg.speed)), ...
         'force_rms_N',sqrt(trapz(t,U(:,1).^2)/t(end)), ...
         'shared_tracking_cost',trapz(t,cost), ...
         'saturation_fraction',mean(any(abs(r.raw_input)>limits'+1e-9,2)), ...
         'tail_lean_span_deg',rad2deg(max(X(tail,7))-min(X(tail,7))), ...
         'final_force_N',U(end,1));
    end
end
