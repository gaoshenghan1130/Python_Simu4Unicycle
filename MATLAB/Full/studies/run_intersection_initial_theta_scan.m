function report = run_intersection_initial_theta_scan(cfg)
%RUN_INTERSECTION_INITIAL_THETA_SCAN First pass/fail boundary on a theta0 slice.
% No gain tuning: uses the production separated-input intersection controller.
% Other initial conditions stay fixed. C0 and the point-reference design are
% constructed for each IC exactly as in run_intersection_sliding_study.
if nargin<1,cfg=struct();end
base=struct('case_config',struct('rod0',0,'yaw_rate0',0),'max_theta_deg',40,'coarse_step_deg',1, ...
 'angle_tolerance_deg',.05,'duration',20,'sample_time',.02, ...
 'tail_seconds',5,'theta_rate_tolerance_deg_s',.01, ...
 'rod_rate_tolerance_m_s',1e-4,'body_rate_tolerance_deg_s',.01, ...
 'speed_tolerance_m_s',1e-3,'show_figures',true,'save_figures',false, ...
 'save_data',false,'output_dir','');
f=fieldnames(cfg);for j=1:numel(f),assert(isfield(base,f{j}),'Unknown option: %s',f{j});end
f=fieldnames(base);for j=1:numel(f),if ~isfield(cfg,f{j}),cfg.(f{j})=base.(f{j});end,end
for name={'max_theta_deg','coarse_step_deg','angle_tolerance_deg','duration', ...
 'sample_time','tail_seconds','theta_rate_tolerance_deg_s','rod_rate_tolerance_m_s', ...
 'body_rate_tolerance_deg_s','speed_tolerance_m_s'}
 validateattributes(cfg.(name{1}),{'numeric'},{'scalar','real','finite','positive'});
end
assert(cfg.tail_seconds<cfg.duration,'Tail must be shorter than duration.');
trial=cfg.case_config;
assert(isstruct(trial)&&isscalar(trial),'case_config must be a scalar struct.');
assert(~isfield(trial,'initial_state')||isempty(trial.initial_state), ...
 'Use scalar IC options; initial_state would override theta0_deg.');
trial.duration=cfg.duration;trial.sample_time=cfg.sample_time;
trial.show_figures=false;trial.save_figures=false;trial.save_data=false;
if ~isfield(trial,'lean_limit_deg'),trial.lean_limit_deg=45;end
assert(cfg.max_theta_deg<trial.lean_limit_deg,'Search cap must be below lean stop.');
rows=struct([]);bounds=struct([]);boundary_runs=cell(2,2);
[ok,origin]=evaluate(0);
assert(ok,'theta0=0 is not admissible under the selected ICs/thresholds.');
for side=1:2
 direction=2*side-3;low=0;last_pass=origin;first_fail=[];high=NaN;capped=true;
 angles=unique([cfg.coarse_step_deg:cfg.coarse_step_deg:cfg.max_theta_deg cfg.max_theta_deg]);
 for angle=angles
  [ok,s]=evaluate(direction*angle);
  if ~ok,high=angle;first_fail=s;capped=false;break;end
  low=angle;last_pass=s;
 end
 if ~capped
  while high-low>cfg.angle_tolerance_deg
   middle=(low+high)/2;[ok,s]=evaluate(direction*middle);
   if ok,low=middle;last_pass=s;else,high=middle;first_fail=s;end
  end
 end
 bound=struct('direction',direction,'last_pass_deg',direction*low, ...
  'first_fail_deg',direction*high,'capped',capped);
 if isempty(bounds),bounds=bound;else,bounds(end+1)=bound;end %#ok<AGROW>
 boundary_runs{side,1}=last_pass;boundary_runs{side,2}=first_fail;
end
report=struct('config',cfg,'cases',struct2table(rows),'bounds',struct2table(bounds), ...
 'boundary_runs',{boundary_runs},'figures',gobjects(0));
report.cases=sortrows(report.cases,'theta0_deg');
if cfg.show_figures||cfg.save_figures
 visible='off';if cfg.show_figures,visible='on';end
 f=figure('Name','Intersection controller: initial lean scan','Visible',visible, ...
  'Position',[80 80 1150 470]);tiledlayout(1,2);
 nexttile;hold on;grid on;T=report.cases;
 plot(T.theta0_deg(T.admissible),T.peak_theta_deg(T.admissible),'o','DisplayName','Settled within limits');
 plot(T.theta0_deg(~T.admissible),T.peak_theta_deg(~T.admissible),'rx','DisplayName','Failed criterion');
 xlabel('\theta(0) (deg)');ylabel('Peak |\theta| (deg)');legend('Location','best');
 title('Initial-condition slice (no gain tuning)');
 nexttile;hold on;grid on;
 for side=1:2
  for kind=1:2
   s=boundary_runs{side,kind};if isempty(s),continue;end
   run=s.runs.intersection;style='-';if kind==2,style='--';end
   plot(run.t,rad2deg(run.X(:,7)),style,'LineWidth',1.3, ...
    'DisplayName',sprintf('IC %.4g deg',s.config.theta0_deg));
  end
 end
 xlabel('Time (s)');ylabel('\theta (deg)');legend('Location','best');
 xlim([0 min(10,cfg.duration)]);title('Boundary transients (settling checked over full run)');
 report.figures=f;
end
if cfg.save_data||cfg.save_figures
 out=cfg.output_dir;
 if isempty(out),out=fullfile(fileparts(fileparts(mfilename('fullpath'))),'results','intersection_initial_theta_scan');end
 if ~isfolder(out),mkdir(out);end
 if cfg.save_data
  data=rmfield(report,'figures');save(fullfile(out,'scan.mat'),'data');
  writetable(report.cases,fullfile(out,'cases.csv'));writetable(report.bounds,fullfile(out,'bounds.csv'));
 end
 if cfg.save_figures,exportgraphics(report.figures,fullfile(out,'initial_theta_scan.png'),'Resolution',160);end
end
disp(report.bounds);
    function [admissible,s]=evaluate(angle)
     c=trial;c.theta0_deg=angle;s=[];
     row=struct('theta0_deg',angle,'admissible',false,'completed',false, ...
      'end_time_s',NaN,'peak_theta_deg',NaN,'final_theta_deg',NaN, ...
      'peak_rod_m',NaN,'saturation_fraction',NaN,'tail_theta_rate_deg_s',NaN, ...
      'tail_rod_rate_m_s',NaN,'tail_body_rate_deg_s',NaN,'tail_speed_error_m_s',NaN, ...
      'reason',"");
     try
      captured=evalc('s=run_intersection_sliding_study(c);'); %#ok<NASGU>
      run=s.runs.intersection;X=run.X;t=run.t;p=s.design.p;
      row.completed=s.metrics.completed;row.end_time_s=t(end);
      row.peak_theta_deg=max(abs(rad2deg(X(:,7))));row.final_theta_deg=rad2deg(X(end,7));
      row.peak_rod_m=s.metrics.peak_rod_m;row.saturation_fraction=s.metrics.saturation_fraction;
      tail=t>=max(0,t(end)-cfg.tail_seconds);
      row.tail_theta_rate_deg_s=max(abs(rad2deg(X(tail,1))));
      row.tail_rod_rate_m_s=max(abs(p.R*X(tail,1)+X(tail,4)));
      row.tail_body_rate_deg_s=max(abs(rad2deg(X(tail,5)-X(tail,3).*tan(X(tail,7)))));
      row.tail_speed_error_m_s=max(abs(p.R*(X(tail,2)-X(tail,3).*tan(X(tail,7)))-s.config.speed));
      settled=row.tail_theta_rate_deg_s<=cfg.theta_rate_tolerance_deg_s ...
       &&row.tail_rod_rate_m_s<=cfg.rod_rate_tolerance_m_s ...
       &&row.tail_body_rate_deg_s<=cfg.body_rate_tolerance_deg_s ...
       &&row.tail_speed_error_m_s<=cfg.speed_tolerance_m_s;
      row.admissible=row.completed&&settled&&all(isfinite(X(:)));
      if ~row.completed
       names=["lean stop","rod stop","body stop"];
       row.reason=names(run.event_index(end));
      elseif ~settled
       row.reason="not settled";
      else
       row.reason="pass";
      end
     catch err
      row.reason="error: "+string(err.message);
     end
     admissible=row.admissible;
     if isempty(rows),rows=row;else,rows(end+1)=row;end
     fprintf('theta0=%+8.4f deg: %s; peak |theta| %.4f deg, end %.3f s\n', ...
      angle,row.reason,row.peak_theta_deg,row.end_time_s);
    end
end
