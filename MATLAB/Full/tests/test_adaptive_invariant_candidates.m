function test_adaptive_invariant_candidates()
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root,fullfile(root,'analysis','invariant_surface'));
evalc('seed=run_study(''feedforward_comparison'',struct(''duration'',.001,''show_figures'',false,''save_figures'',false,''save_data'',false));');
d=seed.design;x=zeros(1,12);x([3 7 9])=[.3 .4 .07];
dx=zeros(1,12);dx([3 7 9])=[-.2 .31 .13];
[~,~,analytic]=adaptive_invariant_candidates(x,d,.47,.2,dx);
h=1e-5;vp=adaptive_invariant_candidates(x+h*dx,d,.47,.2);
vm=adaptive_invariant_candidates(x-h*dx,d,.47,.2);
assert(max(abs((vp-vm)/(2*h)-analytic))<1e-8,'Analytic chain rule mismatch (including lambda_dot).');
v=adaptive_invariant_candidates(x,d,1,0);
assert(abs(v(2)-v(3))<eps&&abs(v(2)-v(4))<eps&&abs(v(2)-v(5))<eps,'Mix endpoint mismatch.');
disp('PASS: full chain rule including adaptive lambda derivative, mixing endpoint.');
end
