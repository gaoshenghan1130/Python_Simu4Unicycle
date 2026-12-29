function test_invariant_candidates()
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root,fullfile(root,'analysis','invariant_surface'));
evalc('seed=run_study(''feedforward_comparison'',struct(''duration'',.001,''show_figures'',false,''save_figures'',false,''save_data'',false));');
d=seed.design;p=d.p;c=p.JPz+p.JR+p.JW2;
x=zeros(12,1);x(2)=d.V;x(7)=.2;x(3)=.3;
[v,~,alpha]=invariant_candidates(x',d,[0 1]);
assert(abs(v(8)-v(2))<1e-14&&abs(v(9)-v(4))<1e-14,'Mix endpoints mismatch.');
% Both integrating-factor functions must have zero reduced derivative at r=0.
dx=zeros(12,1);dx(7)=.23;dx(9)=.37;
dx(3)=(-p.JW1*d.V/c+alpha*x(3)*tan(x(7)))*dx(7);
h=1e-5;
vp=invariant_candidates((x+h*dx)',d,[0 1]);
vm=invariant_candidates((x-h*dx)',d,[0 1]);
derivative=(vp-vm)/(2*h);
assert(max(abs(derivative([5 6])))<1e-8,'Integrating factor does not cancel at r=0.');
x(9)=.07;x(7)=.4;
[~,~,~,analytic]=invariant_candidates(x',d,[.47 .46],dx');
vp=invariant_candidates((x+h*dx)',d,[.47 .46]);
vm=invariant_candidates((x-h*dx)',d,[.47 .46]);
assert(max(abs((vp-vm)/(2*h)-analytic))<1e-7,'Candidate full chain rule mismatch.');
fprintf('PASS: angular quadrature, mixing endpoints, reduced derivative at r=0.\n');
end
