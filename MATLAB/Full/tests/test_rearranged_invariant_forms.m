function test_rearranged_invariant_forms()
root=fileparts(fileparts(mfilename('fullpath')));addpath(root,fullfile(root,'analysis','invariant_surface'));
evalc('seed=run_study(''feedforward_comparison'',struct(''duration'',.001,''show_figures'',false,''save_figures'',false,''save_data'',false));');
d=seed.design;X=zeros(2,12);X(:,7)=[.4;-.3];X(:,9)=[.08;-.04];X(:,3)=[.3;-.2];
dx=zeros(size(X));dx(:,7)=[.2;-.1];dx(:,9)=[.1;-.2];dx(:,3)=[-.3;.4];
[v,R]=rearranged_invariant_forms(X,d,dx);h=1e-5;
vp=rearranged_invariant_forms(X+h*dx,d);vm=rearranged_invariant_forms(X-h*dx,d);
assert(max(abs((vp-vm)/(2*h)-R),[],'all')<1e-7);
a=invariant_candidates(X,d);assert(max(abs(v(:,[1 3])-a(:,[2 4])),[],'all')<1e-12);
[theta,theta_R]=rod_parameter_invariant(X,d,dx);
assert(max(abs(v(:,2)-theta))<1e-12&&max(abs(R(:,2)-theta_R))<1e-12);
w=[.3;-.1;.8];assert(abs(sum(w)-1)<1e-12);
assert(max(abs(((vp-vm)/(2*h))*w-R*w))<1e-7);
fprintf('PASS: latest integral theta form, unchanged sigma/rod forms, weighted full-model derivative.\n');
end
