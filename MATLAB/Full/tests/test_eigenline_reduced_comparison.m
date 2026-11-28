function test_eigenline_reduced_comparison()
% Both implemented reduced laws share one target, including nonzero lean.
root=fileparts(fileparts(mfilename('fullpath')));addpath(root);
s=run_study('eigenline_reduced_comparison',struct('show_figures',false, ...
 'duration',.1,'plant','linear','theta_target_deg',.5));
d=s.design;cfg=s.config;x=d.xe;x(d.idx)=d.ye;
[~,u1,~,z1]=balance_feedforward_control(x,d,'eigenline',cfg);
[~,u2,~,z2]=balance_feedforward_control(x,d,'fixed',cfg);
assert(norm(z1)<1e-12&&norm(z2)<1e-12&&norm(u1-u2)<1e-12);
assert(abs(u1(1)-d.F_e)<1e-12);
assert(norm(d.Al*d.ye+d.Bl*d.F_e)<1e-9);
assert(isequal(s.runs.eigenline.X(1,:),s.runs.fixed.X(1,:)));
% The affine line and the initial invariant leaf meet at alpha=0 only.
for alpha=[-.05 .1]
 x(d.idx)=d.ye+alpha*d.v0;
 [~,u,~,z]=balance_feedforward_control(x,d,'eigenline',cfg);
 assert(norm(z)<1e-12&&abs(u(1)-d.F_e)<1e-10);
 assert(abs(d.w'*(x(d.idx)-d.ye))>1e-6);
end
% Check the literal expanded force expressions used in the documentation.
x=s.initial_state;x(7)=.04;x(9)=.025;x(3)=.12;
delta=x(3)-d.omega_e;k=d.eigenline.K;ell=d.ell;
f1=d.p.mr*(d.p.g*x(7)+d.p.R*d.V*x(3))-k(1)*x(1)-k(2)*x(4) ...
 -k(3)*(x(9)-d.r_e-d.v0(3)*delta)-k(4)*(x(7)-d.theta_e-d.v0(4)*delta);
f2=d.F_e-ell(1)*x(1)-ell(2)*x(4)-ell(3)*(x(9)-d.r_e) ...
 -d.eta*ell(4)*(x(7)-d.theta_e);
[~,u1]=balance_feedforward_control(x,d,'eigenline',cfg);
[~,u2]=balance_feedforward_control(x,d,'fixed',cfg);
assert(abs(u1(1)-f1)<1e-10&&abs(u2(1)-f2)<1e-10);
fprintf('PASS: shared reference, affine target, and expanded reduced force laws.\n');
end
