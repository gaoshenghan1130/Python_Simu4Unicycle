function test_intersection_manifold()
% Check transverse linearization and full-model equilibrium points on the curve.
root=fileparts(fileparts(mfilename('fullpath')));addpath(root);
s=run_study('intersection_sheet',struct('show_figures',false,'duration',.1));
d=s.design;cfg=s.config;E=d.sheet.E;P=pinv(E);J=zeros(3);h=1e-6;
for j=1:3
 xp=d.xe;xm=d.xe;xp(d.idx)=h*P(:,j);xm(d.idx)=-h*P(:,j);
 up=balance_feedforward_control(xp,d,'intersection',cfg);
 um=balance_feedforward_control(xm,d,'intersection',cfg);
 dp=model_rhs(0,xp,up,d.p);dm=model_rhs(0,xm,um,d.p);
 J(:,j)=E*(dp(d.idx)-dm(d.idx))/(2*h);
end
assert(norm(J-(d.sheet.Ae-d.sheet.Be*d.sheet.K),'fro')<1e-6);
for theta=[-.02 0 .04]
 sigma=d.C0-d.kappa*theta;omega=sigma/cos(theta);
 r=eigenline_reference(theta,omega,d);
 x=d.xe;x(2)=d.V+omega*sin(theta);x(3)=sigma;
 x(5)=omega*sin(theta);x(7)=theta;x(9)=r;
 [u,~,~,z]=balance_feedforward_control(x,d,'intersection',cfg);
 dx=model_rhs(0,x,u,d.p);
 assert(norm(z)<1e-12&&norm(dx([1:5 7 9 10]),inf)<1e-9);
 assert(abs(x(3)+d.kappa*x(7)-d.C0)<1e-12);
end
assert(isequal(fieldnames(s.runs),{'intersection'}));
assert(isequal(s.initial_state,s.runs.intersection.X(1,:)'));
fprintf('PASS: intersection points are relative equilibria; transverse Jacobian verified.\n');
end
