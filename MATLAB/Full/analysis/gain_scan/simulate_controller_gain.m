function [run,metrics] = simulate_controller_gain(mode,d,cfg,x0,gain,duration,o)
%SIMULATE_CONTROLLER_GAIN One full-model candidate, with physical stop events.
if strcmp(mode,'intersection'),d.C=gain;else,d.ell=gain;end
strict=isfield(o,'strict')&&o.strict;
rtol=1e-6;atol=1e-8;if strict,rtol=1e-8;atol=1e-10;end
opts=odeset('RelTol',rtol,'AbsTol',atol,'MaxStep',o.max_step,'Events',@stop);
if ~strict,opts=odeset(opts,'Refine',1);end
times=[0 duration];
if strict,times=unique([0:o.sample_time:duration duration]);end
failed=false;failure="";
try
 [t,X,te]=ode45(@rhs,times,x0,opts);
catch exception
 t=0;X=x0';te=[];failed=true;failure=string(exception.message);
end
N=numel(t);U=zeros(N,2);raw=U;
for j=1:N
 [U(j,:),raw(j,:)]=control(X(j,:)');
end
theta=rad2deg(X(:,7));tail=t>=max(0,t(end)-min(5,duration/4));
overshoot=theta_overshoot(theta);
completed=~failed&&isempty(te)&&abs(t(end)-duration)<1e-7&&all(isfinite(X),'all');
tail_span=max(theta(tail))-min(theta(tail));
tail_lean_rate=max(abs(rad2deg(X(tail,1))));
settled=completed&&tail_span<o.tail_lean_tolerance_deg && ...
 tail_lean_rate<o.tail_lean_rate_tolerance_deg_s;
metrics=struct('completed',completed,'settled',settled, ...
 'end_time_s',t(end),'overshoot_deg',overshoot,'peak_lean_deg',max(abs(theta)), ...
 'final_lean_deg',theta(end),'tail_lean_span_deg',tail_span, ...
 'tail_lean_rate_deg_s',tail_lean_rate,'peak_rod_m',max(abs(X(:,9))), ...
 'final_rod_m',X(end,9),'peak_pitch_deg',max(abs(rad2deg(X(:,10)))), ...
 'peak_force_N',max(abs(U(:,1))),'peak_torque_Nm',max(abs(U(:,2))), ...
 'saturation_fraction',mean(any(abs(raw)>[cfg.force_limit cfg.torque_limit]+1e-9,2)), ...
 'failure',failure);
run=struct('t',t,'X',X,'U',U,'raw_input',raw);
    function [u,raw_input]=control(x)
     if strcmp(mode,'intersection')
      if nargout<2
       u=intersection_sliding_control(0,x,d,cfg);
      else
       [u,info]=intersection_sliding_control(0,x,d,cfg);raw_input=info.raw;
      end
     else
      [u,raw_input]=balance_feedforward_control(x,d,'state',cfg);
     end
    end
    function dx=rhs(t,x)
     u=control(x);dx=model_rhs(t,x,u,d.p);
    end
    function [v,terminal,direction]=stop(~,x)
     v=[deg2rad(cfg.lean_limit_deg);cfg.rod_stop;deg2rad(cfg.body_limit_deg)]-abs(x([7 9 10]));
     terminal=ones(3,1);direction=-ones(3,1);
    end
end
