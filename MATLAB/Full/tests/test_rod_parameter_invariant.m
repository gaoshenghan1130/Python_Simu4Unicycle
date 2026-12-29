function test_rod_parameter_invariant()
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root,fullfile(root,'analysis','invariant_surface'));
evalc('seed=run_study(''feedforward_comparison'',struct(''duration'',.001,''show_figures'',false,''save_figures'',false,''save_data'',false));');
d=seed.design;p=d.p;c=p.JPz+p.JR+p.JW2;hc=c-p.JW1-(p.JPy+p.JPz-p.JPx);
X=zeros(3,12);X(:,7)=[.4;-.6;0];X(:,9)=[.07;-.03;.1];X(:,3)=[.3;-.2;.1];
dx=zeros(size(X));dx(:,7)=[.23;-.1;.2];dx(:,9)=[.37;-.2;.1];
t=X(:,7);r=X(:,9);s=X(:,3);D=c+p.mr*r.^2-p.R*p.mr*r.*tan(t);
Q=p.R*p.mr*r.*(1+1./cos(t).^2)+(hc+p.mr*r.^2).*tan(t);
dx(:,3)=(-p.JW1*d.V+s.*Q)./D.*dx(:,7)-2*p.mr*r.*s./D.*dx(:,9);
[v,R,Rred]=rod_parameter_invariant(X,d,dx);
assert(max(abs(R-Rred))<1e-10,'Theta-rate cancellation failed.');
h=1e-5;vp=rod_parameter_invariant(X+h*dx,d);vm=rod_parameter_invariant(X-h*dx,d);
assert(max(abs((vp-vm)/(2*h)-R))<1e-7,'Parameter derivatives failed.');
assert(abs(v(3)-s(3))<1e-12,'Angular integration origin mismatch.');
X(:,9)=0;v=rod_parameter_invariant(X,d);a=invariant_candidates(X,d);
assert(max(abs(v-a(:,5)))<1e-8,'Zero-rod limit mismatch.');
fprintf('PASS: parameter integrating factor, full gradient, reduced cancellation, r=0 limit.\n');
end
