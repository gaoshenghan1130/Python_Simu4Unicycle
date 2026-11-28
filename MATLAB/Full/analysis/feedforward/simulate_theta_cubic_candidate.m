function result = simulate_theta_cubic_candidate(strength,d,cfg,x0,opts)
%SIMULATE_THETA_CUBIC_CANDIDATE One current-state controller, no LQR redesign.
cfg.theta_cubic_gain=strength/deg2rad(opts.theta_scale_deg)^2;
result=struct('strength',strength,'k3',cfg.theta_cubic_gain,'completed',false, ...
 'accepted',false,'overshoot_deg',Inf,'peak_theta_deg',NaN,'peak_force_N',NaN, ...
 'peak_rod_m',NaN,'final_theta_deg',NaN,'tail_span_deg',NaN, ...
 'end_time_s',0,'reason',"",'run',[]);
try
 ode_opts=odeset('RelTol',opts.rel_tol,'AbsTol',opts.abs_tol, ...
     'MaxStep',opts.max_step,'Events',@stop);
 [t,X,te,xe,ie]=ode45(@rhs,[0 cfg.duration],x0,ode_opts);
 result.completed=t(end)>=cfg.duration-1e-8;result.end_time_s=t(end);
 error_deg=rad2deg(X(:,7)-d.theta_e);
 result.peak_theta_deg=max(abs(rad2deg(X(:,7))));
 result.overshoot_deg=max(0,max(abs(error_deg))-abs(error_deg(1)));
 result.final_theta_deg=rad2deg(X(end,7));result.peak_rod_m=max(abs(X(:,9)));
 tail=t>=max(0,t(end)-opts.tail_duration);
 result.tail_span_deg=max(error_deg(tail))-min(error_deg(tail));
 final_dx=rhs(t(end),X(end,:)');
 result.accepted=result.completed&&max(abs(error_deg(tail)))<=opts.tail_error_deg ...
     &&result.tail_span_deg<=opts.tail_span_deg ...
     &&norm(final_dx([1:5 7 9 10]),inf)<=opts.final_rate_tol;
 if ~result.completed,result.reason="stop limit";
 elseif ~result.accepted,result.reason="not settled";
 else,result.reason="accepted";end
 % Evaluate force at all adaptive solver output points to capture short peaks.
 U=zeros(numel(t),2);raw=U;ff=U;Z=zeros(numel(t),4);
 for j=1:numel(t)
     [U(j,:),raw(j,:),ff(j,:),Z(j,:)]=balance_feedforward_control(X(j,:)',d,'state',cfg);
 end
 result.peak_force_N=max(abs(U(:,1)));
 result.run=struct('t',t,'X',X,'U',U,'raw_input',raw,'feedforward',ff, ...
     'error',Z,'reference_rod',X(:,9)-Z(:,3), ...
     'event_time',te,'event_state',xe,'event_index',ie);
catch err
 result.accepted=false;result.reason=string(err.message);
end
    function dx=rhs(t,x)
        u=balance_feedforward_control(x,d,'state',cfg);
        dx=model_rhs(t,x,u,d.p);
    end
    function [value,terminal,direction]=stop(~,x)
        value=[deg2rad(cfg.lean_limit_deg);cfg.rod_stop;deg2rad(cfg.body_limit_deg)]-abs(x([7 9 10]));
        terminal=ones(3,1);direction=-ones(3,1);
    end
end
