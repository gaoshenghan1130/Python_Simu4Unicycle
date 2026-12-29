function run = simulate_invariant_trajectory(x0,d,cfg,horizon,direction,start_time)
% Integrate the SAME autonomous closed loop over [0,+T] or [0,-T].
% No reversal of feedback gains, damping, input, or initial velocities.
assert(ismember(direction,[-1 1])&&horizon>0);
if nargin<6,start_time=0;end
logged_t=[];logged_X=[];failure="";
mass_rcond_min=1e-10;
if isfield(cfg,'mass_rcond_min'),mass_rcond_min=cfg.mass_rcond_min;end
opts=odeset('RelTol',cfg.rel_tol,'AbsTol',cfg.abs_tol,'MaxStep',cfg.max_step, ...
    'Refine',1,'Events',@stop,'OutputFcn',@record);
te=[];xe=[];ie=[];
try
 [t,X,te,xe,ie]=ode45(@rhs,[start_time start_time+direction*horizon],x0,opts);
catch err
 % Retain accepted solver points, never invent a continuation after an error.
 assert(~isempty(logged_t),'Integration failed before an accepted step: %s',err.message);
 t=logged_t;X=logged_X;failure=string(err.message);
end
U=zeros(numel(t),2);raw=U;ff=U;Z=zeros(numel(t),4);dx=zeros(numel(t),12);
for j=1:numel(t)
 [U(j,:),raw(j,:),ff(j,:),Z(j,:)]=balance_feedforward_control(X(j,:)',d,'state',cfg);
 dx(j,:)=model_rhs(t(j),X(j,:)',U(j,:)',d.p)';
end
candidate=approximate_invariant(X,d,dx);
initial=approximate_invariant(x0',d);
run=struct('t',t,'X',X,'U',U,'state_derivative',dx,'raw_input',raw,'feedforward',ff,'error',Z, ...
    'reference_rod',X(:,9)-Z(:,3),'event_time',te,'event_state',xe,'event_index',ie, ...
    'direction',direction,'requested_horizon',horizon, ...
    'completed',abs(t(end)-start_time)>=horizon-1e-8,'integration_error',failure, ...
    'candidate',candidate,'initial_candidate',initial, ...
    'nonlinear_residual',candidate.normalized-initial.normalized, ...
    'linear_residual',candidate.linear-initial.linear);
if failure~="",run.stop_reason="integration error: "+failure;
elseif ~isempty(ie)
 labels=["lean angle limit","rod displacement limit","body angle limit","mass-matrix conditioning limit"];
 run.stop_reason=labels(ie(end));
elseif run.completed,run.stop_reason="requested horizon";
else,run.stop_reason="solver stopped early";end
    function dx=rhs(t,x)
        if rcond(mass_matrix(x,d.p))<mass_rcond_min
            error('FullModel:IllConditionedMassMatrix', ...
                'Mass-matrix reciprocal condition number fell below %.3g.',mass_rcond_min);
        end
        u=balance_feedforward_control(x,d,'state',cfg);
        dx=model_rhs(t,x,u,d.p);
    end
    function [v,terminal,crossing]=stop(~,x)
        v=[deg2rad(cfg.lean_limit_deg);cfg.rod_stop;deg2rad(cfg.body_limit_deg)]-abs(x([7 9 10]));
        v(4)=rcond(mass_matrix(x,d.p))-mass_rcond_min;
        terminal=ones(4,1);crossing=-ones(4,1);
    end
    function status=record(tout,yout,flag)
        status=0;
        if strcmp(flag,'init')
            logged_t=tout(1);logged_X=yout(:,1)';
        elseif isempty(flag)
            logged_t=[logged_t;tout(:)];logged_X=[logged_X;yout']; %#ok<AGROW>
        end
    end
end
