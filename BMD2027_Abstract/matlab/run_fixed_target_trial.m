function trial=run_fixed_target_trial()
% Nonlinear fixed-target trials; preserves the abstract's existing data.
folder=fileparts(fileparts(mfilename('fullpath')));repo=fileparts(folder);
addpath(fullfile(repo,'MATLAB','Full','model'));
s=load(fullfile(folder,'data','results.mat'));r=s.result;d=r.design;p=d.p;
x0=r.initial_state;xe=r.xe;idx=d.idx;theta_e=0;re=xe(3);sigma3e=xe(5);
% Fff is unchanged and uses CURRENT theta and sigma3. Only re is fixed.
Efix=[1 0 0 0 0;0 1 0 0 0;0 0 1 0 0;0 0 0 d.eta 0];
Az=(Efix*(d.Alat+d.Blat*d.f)*d.T)/(Efix*d.T);
Bz=Efix*d.Blat;
tunedfile=fullfile(folder,'data','fixed_target_tuned.mat');
if isfile(tunedfile)
 tuned=load(tunedfile,'ell');ellfixed=reshape(tuned.ell,1,4);
else
 ellfixed=lqr(Az,Bz,d.Qerror,d.rho);
end
ells=[d.ell;ellfixed];runs=cell(1,2);poles=cell(1,2);
for method=1:2
 ell=ells(method,:);K=ell*Efix-d.f;
 poles{method}=eig(d.T'*(d.Alat-d.Blat*K)*d.T);
 if method==2,assert(all(real(poles{method})<0));end
 opts=odeset('RelTol',1e-10,'AbsTol',1e-12,'MaxStep',.005,'Events',@guard);
 [t,X,te,~,ie]=ode15s(@rhs,(0:.01:r.duration)',x0,opts);
 U=zeros(numel(t),2);for j=1:numel(t),U(j,:)=control(X(j,:)')';end
 met=struct('end_time',t(end),'peak_lean_deg',max(abs(rad2deg(X(:,7)))), ...
 'final_lean_deg',rad2deg(X(end,7)),'peak_mass_m',max(abs(X(:,9))), ...
 'peak_force_N',max(abs(U(:,1))));
 runs{method}=struct('t',t,'X',X,'U',U,'event_time',te,'event_index',ie,'metrics',met);
 disp(met);
end
trial=struct('design',d,'initial_state',x0,'theta_e',theta_e,'r_e',re, ...
 'sigma3_e',sigma3e,'C0',r.C0,'ells',ells,'poles',{poles},'runs',{runs}, ...
 'description','Fixed re and theta_e, current-state Fff, no extra sigma3 error term');
save(fullfile(folder,'data','fixed_target_trial.mat'),'trial');
 function u=control(x)
  ff=p.mr*(p.g*x(7)+p.R*d.V*x(3));
  F=ff-ell(1)*x(1)-ell(2)*x(4)-ell(3)*(x(9)-re)-d.eta*ell(4)*(x(7)-theta_e);
  lon=[x(2)-x(3)*tan(x(7))-d.V;x(5)-x(3)*tan(x(7));x(10)];
  u=[F;p.BP*d.V-d.Kl*lon];
 end
 function dx=rhs(t,x),dx=model_rhs(t,x,control(x),p);end
 function [value,terminal,direction]=guard(~,x)
  value=[deg2rad(85)-abs(x(7));deg2rad(85)-abs(x(10))];terminal=[1;1];direction=[-1;-1];
 end
end
