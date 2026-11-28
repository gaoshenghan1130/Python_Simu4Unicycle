function test_current_rod_ff_design()
% Check the actual nonlinear controller derivative against the redesigned LQR.
root=fileparts(fileparts(mfilename('fullpath')));addpath(root);
captured=evalc('s=run_study(''feedforward_comparison'',struct(''duration'',.001,''rod_reference'',''state'',''show_figures'',false));'); %#ok<NASGU>
d=s.design;cfg=s.config;
new=balance_current_rod_design(d,[2 2 20 20],.1);
d.ell=new.gain;d=balance_feedforward_diagnostics(d,cfg);
assert(norm(sort(d.state_poles)-sort(new.poles),inf)<1e-8);
L=d.T/(new.E*d.T);J=zeros(4);h=1e-6;
for j=1:4
 xp=d.xe;xm=d.xe;xp(d.idx)=xp(d.idx)+h*L(:,j);xm(d.idx)=xm(d.idx)-h*L(:,j);
 [~,up]=balance_feedforward_control(xp,d,'state',cfg);
 [~,um]=balance_feedforward_control(xm,d,'state',cfg);
 fp=model_rhs(0,xp,up,d.p);fm=model_rhs(0,xm,um,d.p);
 J(:,j)=new.E*(fp(d.idx)-fm(d.idx))/(2*h);
end
assert(norm(J-(new.Az-new.Bz*new.gain),'fro')<1e-5);
assert(all(real(eig(J))<0));
fprintf('PASS: actual current-reference feedback matches the stable redesigned error dynamics.\n');
end
