function result=run_moving_reference_baseline(theta0)
% Reproduce the final abstract's nonlinear recovery example and all figures.
% Run from any working directory. Requires the repository's MATLAB/Full/model
% and config folders, and MATLAB Control System Toolbox (lqr).
% The proposed controller is 5D; the naive LQR uses 4 balance states.
% The simulated plant has 12 nonlinear
% states. No force/torque clipping and no rod-position limits are applied.
if nargin<1,theta0=4;end
validateattributes(theta0,{'numeric'},{'scalar','real','finite','positive','<',85});
folder=fileparts(fileparts(mfilename('fullpath')));repo=fileparts(folder);
addpath(fullfile(repo,'MATLAB','Full','model'),fullfile(repo,'MATLAB','Full','config'));
figdir=fullfile(folder,'figures');datadir=fullfile(folder,'data');
if ~isfolder(datadir),mkdir(datadir);end
p=model_parameters();p.BR=0;p.BP=0;speed=1.2;V=speed/p.R;
xbar=zeros(12,1);xbar(2)=V;ubar=[0;p.BP*V];
A=zeros(12);B=zeros(12,2);h=1e-20;
for j=1:12
 x=xbar;x(j)=x(j)+1i*h;A(:,j)=imag(model_rhs(0,x,ubar,p))/h;
end
for j=1:2
 u=ubar;u(j)=u(j)+1i*h;B(:,j)=imag(model_rhs(0,xbar,u,p))/h;
end
idx=[1 4 9 7 3];lon=[2 5 10];Alat=A(idx,idx);Blat=B(idx,1);
kappa=p.JW1*V/(p.JPz+p.JR+p.JW2);eta=sqrt(1+kappa^2);
w=[0;0;0;kappa;1];
T=[1 0 0 0;0 1 0 0;0 0 1 0;0 0 0 1/eta;0 0 0 -kappa/eta];
assert(norm(w'*Alat)<1e-9 && norm(w'*Blat)<1e-9);
assert(rank(ctrb(Alat,Blat))==4);
GT=p.g*(p.R*(p.mp+p.mw+p.mr)+p.h*p.mp);
H=p.JW1+p.R^2*(p.mp+p.mw+p.mr)+p.R*p.mp*p.h;
a=GT/(p.g*p.mr);b=H*V/(p.g*p.mr);
E=[1 0 0 0 0;0 1 0 0 0;0 0 1 -a -b;0 0 0 eta 0];
f=[0 0 0 p.mr*p.g p.mr*p.R*V];rho=.1;
Qerror=diag([2 2 20 20]);Qpure=diag([2 2 20 20]);
Az=(E*(Alat+Blat*f)*T)/(E*T);Bz=E*Blat;
ell=lqr(Az,Bz,Qerror,rho);Keq=ell*E-f;
Ac=T'*Alat*T;Bc=T'*Blat;
A4=Alat(1:4,1:4);B4=Blat(1:4);
K4=lqr(A4,B4,Qpure,rho);Kpure=[K4 0];
assert(all(real(eig(A4-B4*K4))<0));
Kl=lqr(A(lon,lon),B(lon,2),diag([1 1 5]),.1);
assert(all(real(eig(T'*(Alat-Blat*Keq)*T))<0));
% The naive baseline is not redesigned on an invariant leaf.
% Its four-state design ignores yaw as a state and uses zero references.
% The error-coordinate cost is equivalent to a physical-input cost WITH N.
Qc=T'*(E'*Qerror*E+rho*f'*f)*T;N=-rho*T'*f';
Kmatched=lqr(Ac,Bc,Qc,rho,N);
assert(norm(Kmatched-Keq*T)<1e-7);
design=struct('p',p,'speed',speed,'V',V,'idx',idx,'Alat',Alat,'Blat',Blat, ...
 'Along',A(lon,lon),'Blong',B(lon,2),'w',w,'T',T,'a',a,'b',b, ...
 'kappa',kappa,'eta',eta,'E',E,'f',f,'ell',ell,'Keq',Keq, ...
 'Kpure',Kpure,'K4',K4,'A4',A4,'B4',B4,'Kl',Kl,'Qerror',Qerror,'Qpure',Qpure,'rho',rho);
% Re-evaluate the same initial lean under the revised undamped comparison.
duration=60;x0=zeros(12,1);x0(2)=V;x0(7)=deg2rad(theta0);
C0=w'*x0(idx);xe=[0;0;b*C0;0;C0];Fe=p.mr*p.R*V*C0;
names={'Equilibrium feedforward','Zero-reference LQR'};runs=cell(1,2);
opts=odeset('RelTol',1e-10,'AbsTol',1e-12,'MaxStep',.005,'Events',@guard);
for method=1:2
 [t,X,te,~,ie]=ode15s(@rhs,(0:.01:duration)',x0,opts);
 U=zeros(numel(t),2);for j=1:numel(t),U(j,:)=control(X(j,:)')';end
 tail=t>=max(0,t(end)-2);rd=p.R*X(:,1)+X(:,4);completed=t(end)>=duration-1e-7;
 recovered=completed && max(abs(rad2deg(X(tail,7))))<.1 && max(abs(X(tail,1)))<.01 ...
  && max(abs(rd(tail)))<.005 && max(abs(rad2deg(X(tail,10))))<.1;
 met=struct('recovered',recovered,'completed',completed,'end_time',t(end), ...
  'peak_lean_deg',max(abs(rad2deg(X(:,7)))),'peak_mass_m',max(abs(X(:,9))), ...
  'peak_force_N',max(abs(U(:,1))),'peak_torque_Nm',max(abs(U(:,2))), ...
  'final_lean_deg',rad2deg(X(end,7)),'final_body_deg',rad2deg(X(end,10)), ...
  'tail20_min_lean_deg',min(rad2deg(X(t>=max(0,t(end)-20),7))), ...
  'tail20_max_lean_deg',max(rad2deg(X(t>=max(0,t(end)-20),7))));
 runs{method}=struct('name',names{method},'t',t,'X',X,'U',U,'event_time',te,'event_index',ie,'metrics',met);
 fprintf('%s: recovered=%d; end=%.6fs; peak lean=%.6fdeg\n',names{method},recovered,t(end),met.peak_lean_deg);
end
% Outcomes are measured, not enforced: the new baseline may change them.

assert(p.BR==0 && p.BP==0,'Passive damping must be zero.');
assert(norm(runs{2}.U(:,1)+runs{2}.X(:,idx(1:4))*K4',inf)<1e-8, ...
 'Baseline must use zero references without an equilibrium offset.');
reference=a*runs{1}.X(:,7)+b*runs{1}.X(:,3);
x=runs{1}.X;
force=p.mr*(p.g*x(:,7)+p.R*V*x(:,3))-ell(1)*x(:,1)-ell(2)*x(:,4) ...
 -ell(3)*(x(:,9)-reference)-eta*ell(4)*x(:,7);
assert(norm(force-runs{1}.U(:,1),inf)<1e-8,'Actual reference/force mismatch.');
result=struct('design',design,'theta0_deg',theta0,'duration',duration,'C0',C0,'xe',xe,'Fe',Fe, ...
 'initial_state',x0,'runs',{runs},'controller_reference',reference, ...
 'force_limit',Inf,'torque_limit',Inf,'rod_limit',Inf,'tilt_guard_deg',85);
save(fullfile(datadir,'results.mat'),'result');
summary=struct('plant','12-state nonlinear full model','controllers','5D equilibrium feedforward versus naive zero-reference 4-state LQR', ...
 'theta0_deg',theta0,'speed',speed,'damping_BR',p.BR,'damping_BP',p.BP,'baseline_reference',zeros(4,1),'force_clipping',false, ...
 'torque_clipping',false,'rod_stop',false,'tilt_guard_deg',85, ...
 'equilibrium_feedforward',runs{1}.metrics,'pure_lqr',runs{2}.metrics, ...
 'Keq',Keq,'Kpure',Kpure);
fid=fopen(fullfile(datadir,'metrics.json'),'w');fprintf(fid,'%s\n',jsonencode(summary,'PrettyPrint',true));fclose(fid);
disp(summary);
 function u=control(x)
  if method==1
   F=Fe-Keq*(x(idx)-xe);
  else
   F=-K4*x(idx(1:4)); % ALL balance references zero; no Fe, xe, C0 or T.
  end
  longitudinal=[x(2)-x(3)*tan(x(7))-V;x(5)-x(3)*tan(x(7));x(10)];
  u=[F;p.BP*V-Kl*longitudinal];
 end
 function dx=rhs(t,x),dx=model_rhs(t,x,control(x),p);end
 function [value,terminal,direction]=guard(~,x)
  value=[deg2rad(85)-abs(x(7));deg2rad(85)-abs(x(10))];terminal=[1;1];direction=[-1;-1];
 end
end
