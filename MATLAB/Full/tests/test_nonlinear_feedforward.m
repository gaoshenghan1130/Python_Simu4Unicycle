function test_nonlinear_feedforward()
% Exact full-model equilibrium and independent force/rod reference choices.
root=fileparts(fileparts(mfilename('fullpath')));addpath(root);
s=run_study('feedforward_comparison',struct('show_figures',false, ...
 'duration',.02,'theta_target_deg',.5));
d=s.design;cfg=s.config;p=d.p;
assert(strcmp(cfg.equilibrium_model,'nonlinear'));
xe=zeros(12,1);xe(7)=d.theta_e;xe(9)=d.r_e;xe(3)=d.omega_e;
xe(2)=d.V+xe(3)*tan(xe(7));xe(5)=xe(3)*tan(xe(7));
dx=model_rhs(0,xe,[d.F_e;0],p);
assert(norm(dx([1:5 7 9 10]),inf)<1e-8,'Reference is not an exact relative equilibrium.');
for rod={'fixed','state'}
 cfg.rod_reference=rod{1};
 for mode={'fixed','state'}
  [~,raw,~,z]=balance_feedforward_control(xe,d,mode{1},cfg);
  assert(norm(z,inf)<1e-11&&norm(raw-[d.F_e;0],inf)<1e-8);
 end
end
x=xe;x(7)=.07;x(3)=.2;x(9)=.03;x(1)=.01;x(4)=.002;
Omega=x(3)/cos(x(7));
Fc=p.mr*(p.R*(d.V+Omega*sin(x(7)))*Omega*cos(x(7)) ...
 +p.g*sin(x(7))-x(9)*Omega^2*cos(x(7))^2);
rc=eigenline_reference(x(7),Omega,d);
for rod={'fixed','state'}
 cfg.rod_reference=rod{1};
 for mode={'fixed','state'}
  [~,raw,ff,z]=balance_feedforward_control(x,d,mode{1},cfg);
  reference=d.r_e;if strcmp(rod{1},'state'),reference=rc;end
  force=d.F_e;if strcmp(mode{1},'state'),force=Fc;end
  assert(abs(z(3)-(x(9)-reference))<1e-12);
  assert(abs(ff(1)-force)<1e-12);
  assert(abs(raw(1)-(force-d.ell*z))<1e-10);
 end
end
% Current FF uses actual r rather than silently substituting the equilibrium r.
cfg.rod_reference='fixed';[~,~,ff]=balance_feedforward_control(x,d,'state',cfg);
x(9)=x(9)+.001;[~,~,ff2]=balance_feedforward_control(x,d,'state',cfg);
assert(abs(ff2(1)-ff(1)+p.mr*.001*Omega^2*cos(x(7))^2)<1e-12);
fprintf('PASS: exact nonlinear equilibrium, yaw conversion, and four force/rod choices.\n');
end
