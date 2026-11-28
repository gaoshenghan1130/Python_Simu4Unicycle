function test_approximate_invariant()
root=fileparts(fileparts(mfilename('fullpath')));addpath(root,fullfile(root,'analysis','invariant_surface'));
z=evalc('seed=run_study(''feedforward_comparison'',struct(''duration'',.001,''show_figures'',false));'); %#ok<NASGU>
d=seed.design;p=d.p;c=p.JPz+p.JR+p.JW2;
for j=1:10
 x=d.xe;x(1)=.1*sin(j);x(3)=.3*cos(j);x(4)=.05*sin(2*j);
 x(7)=.2*cos(2*j);x(9)=.05*sin(3*j);
 [~,~,~,sdot]=balance_rod_reference_rate(x,d);
 dx=zeros(1,12);dx(7)=x(1);dx(9)=x(4)+p.R*x(1);dx(3)=sdot;
 a=approximate_invariant(x',d,dx);
 assert(abs(a.full_Hdot-a.reduced_Hdot)<1e-12,'Eq.12.9 chain rule mismatch.');
 D=(c+p.mr*x(9)^2)*cos(x(7))-p.R*p.mr*x(9)*sin(x(7));
 xp=x;xp(3)=(a.H-p.JW1*d.V*sin(x(7)))/D;
 ap=approximate_invariant(xp',d);assert(abs(ap.H-a.H)<1e-12);
end
cfg=seed.config;cfg.rel_tol=1e-10;cfg.abs_tol=1e-12;cfg.max_step=1e-5;
cfg.force_limit=Inf;cfg.rod_reference='state';cfg.track_rod_reference_rate=false;
q=balance_current_rod_design(d,[2 2 20 20],.1);d.ell=q.gain;
x=seed.initial_state;u=balance_feedforward_control(x,d,'state',cfg);f=model_rhs(0,x,u,p);
h=1e-6;back=simulate_invariant_trajectory(x,d,cfg,h,-1);
assert(back.t(end)<0&&norm(back.X(end,:)'-x+h*f,inf)<1e-8,'Backward-time sign error.');
returned=simulate_invariant_trajectory(back.X(end,:)',d,cfg,h,1);
assert(norm(returned.X(end,:)'-x,inf)<1e-8,'Short backward/forward round trip failed.');
shifted=simulate_invariant_trajectory(x,d,cfg,h,-1,17);
assert(shifted.completed&&abs(shifted.t(1)-17)<eps ...
    &&abs(shifted.t(end)-(17-h))<1e-12,'Nonzero physical start time failed.');
assert(norm(shifted.X(end,:)-back.X(end,:),inf)<1e-8,'Autonomous trajectory changed with time origin.');
disp('PASS: Eq.12.9 derivative, level surface, backward-time sign and round trip.');
end
