function test_feedforward_comparison()
% Verify the implemented force derivatives against both reported pole models.
root=fileparts(fileparts(mfilename('fullpath')));addpath(root);
s=run_study('feedforward_comparison',struct('show_figures',false,'duration',.1,'plant','linear'));
d=s.design;cfg=s.config;
assert(isequal(s.runs.fixed.X(1,:),s.runs.state.X(1,:)));
x=d.xe;x(d.idx)=d.ye;
[~,uf]=balance_feedforward_control(x,d,'fixed',cfg);
[~,us]=balance_feedforward_control(x,d,'state',cfg);
assert(norm(uf-us,inf)<1e-12);
modes={'fixed','state'};expected={d.fixed_matrix,d.state_matrix};
for k=1:2
 J=zeros(4);h=1e-6;
 for j=1:4
  xp=x;xm=x;xp(d.idx)=xp(d.idx)+h*d.T(:,j);xm(d.idx)=xm(d.idx)-h*d.T(:,j);
  [~,up]=balance_feedforward_control(xp,d,modes{k},cfg);
  [~,um]=balance_feedforward_control(xm,d,modes{k},cfg);
  J(:,j)=d.T'*(d.Al*(xp(d.idx)-xm(d.idx))+d.Bl*(up(1)-um(1)))/(2*h);
 end
 assert(norm(J-expected{k},'fro')<1e-6);
end
x=s.initial_state;x(7)=.04;x(3)=.12;
[~,uf,~,zf]=balance_feedforward_control(x,d,'fixed',cfg);
[~,us,~,zs]=balance_feedforward_control(x,d,'state',cfg);
assert(isequal(zf([1 2 4]),zs([1 2 4]))&&abs(uf(2)-us(2))<1e-12);
assert(isequal(zf,zs));
assert(abs(zf(3)-(x(9)-d.r_e))<1e-12);
delta=d.p.mr*(d.p.g*x(7)+d.p.R*d.V*x(3))-d.F_e;
assert(abs(us(1)-uf(1)-delta)<1e-10);
cfg.current_rate='yaw_rate';
[~,uy]=balance_feedforward_control(x,d,'state',cfg);
delta_rate=x(3)*(1/cos(x(7))-1);
expected=d.p.mr*d.p.R*d.V*delta_rate;
assert(abs(uy(1)-us(1)-expected)<1e-10);
fprintf('PASS: current force FF, fixed rod target, and closed-loop Jacobians.\n');
end
