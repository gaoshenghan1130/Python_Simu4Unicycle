function test_rod_reference_rate()
% Verify nonlinear reference derivatives and implemented LQR error dynamics.
root=fileparts(fileparts(mfilename('fullpath')));addpath(root);
cfg=struct('duration',.001,'show_figures',false,'save_figures',false, ...
 'rod_reference','state','equilibrium_model','nonlinear','force_limit',Inf);
captured=evalc('s=run_study(''feedforward_comparison'',cfg);'); %#ok<NASGU>
d=s.design;p=d.p;
for th=[-.12 0 .17]
 x=d.xe;x(7)=th;x(3)=.3;x(9)=.04;x(1)=.08;x(4)=-.03;
 [~,rate,grad,sdot]=balance_rod_reference_rate(x,d);
 h=1e-6;
 ft=@(a,b)eigenline_reference(a,b/cos(a),d);
 fd=[(ft(th+h,x(3))-ft(th-h,x(3)))/(2*h), ...
     (ft(th,x(3)+h)-ft(th,x(3)-h))/(2*h)];
 assert(norm(grad-fd,inf)<1e-7);
 assert(abs(rate-grad*[x(1);sdot])<1e-12);
 % Independently verify the reduced yaw equation using full model row 3.
 x(10)=0;x(2)=d.V+x(3)*tan(th);x(5)=x(3)*tan(th);
 acceleration=zeros(5,1);acceleration(3)=sdot;
 acceleration(2)=sdot*tan(th)+x(3)/cos(th)^2*x(1);
 residual=mass_matrix(x,p)*acceleration+model_residual(x,[0;0],p);
 assert(abs(residual(3))<1e-10);
end
new=balance_current_rod_design(d,[2 2 20 20],.1,true);
d.ell=new.gain;
s.config.track_rod_reference_rate=true;
% Compare the implemented full controller linearization to the design poles
% at straight rolling; projection removes the neutral invariant coordinate.
L=d.T/(new.E*d.T);J=zeros(4);h=1e-6;
for j=1:4
 delta=zeros(12,1);delta(d.idx)=L(:,j)*h;
 xp=d.xe+delta;xm=d.xe-delta;
 up=balance_feedforward_control(xp,d,'state',s.config);
 um=balance_feedforward_control(xm,d,'state',s.config);
 fp=model_rhs(0,xp,up,p);fm=model_rhs(0,xm,um,p);
 J(:,j)=new.E*(fp(d.idx)-fm(d.idx))/(2*h);
end
assert(norm(J-(new.Az-new.Bz*new.gain),'fro')<1e-5);
disp('PASS: nonlinear rod reference gradient, reduced yaw equation and closed-loop linearization.');
end
