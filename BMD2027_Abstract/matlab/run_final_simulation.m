function result=run_final_simulation(theta0)
% Primary abstract reproduction: fixed target, five gains, current-state feedforward.
% The historical results.mat is retained as model/design metadata.
if nargin<1,theta0=4;end
validateattributes(theta0,{'numeric'},{'scalar','real','finite','positive','<',85});
folder=fileparts(fileparts(mfilename('fullpath')));repo=fileparts(folder);
addpath(fullfile(repo,'MATLAB','Full','model'));
s=load(fullfile(folder,'data','five_gain_feedforward_final.mat'),'result');result=s.result;d=result.design;p=d.p;
gains=reshape(d.gains,1,5);
x0=zeros(12,1);x0(2)=d.V;x0(7)=deg2rad(theta0);
C0=d.w'*x0(d.idx);re=d.b*C0;theta_e=0;xe=[0;0;re;theta_e;C0];
E=eye(5);K=gains-d.f;
assert(all(real(eig(d.T'*(d.Alat-d.Blat*K)*d.T))<0));
opts=odeset('RelTol',1e-10,'AbsTol',1e-12,'MaxStep',.005,'Events',@guard);
[t,X,te,~,ie]=ode15s(@rhs,(0:.005:60)',x0,opts);
U=zeros(numel(t),2);for j=1:numel(t),U(j,:)=control(X(j,:)')';end
metrics=struct('end_time',t(end),'peak_lean_deg',max(abs(rad2deg(X(:,7)))), ...
 'final_lean_deg',rad2deg(X(end,7)),'peak_mass_m',max(abs(X(:,9))), ...
 'peak_force_N',max(abs(U(:,1))));
result.design.gains=gains;result.design.ell=gains;result.design.E=E;result.design.Keq=K;
result.initial_state=x0;result.theta0_deg=theta0;result.C0=C0;
result.xe=xe;result.Fe=p.mr*p.R*d.V*C0;
result.runs={struct('name','Five-gain fixed target with feedforward','t',t,'X',X,'U',U, ...
 'event_time',te,'event_index',ie,'metrics',metrics)};
result.controller_reference=re*ones(size(t));
save(fullfile(folder,'data','five_gain_feedforward_final.mat'),'result');
export_abstract_figures(result);disp(metrics);
 function u=control(x)
  F=d.f*x(d.idx)-gains*(x(d.idx)-xe);
  lon=[x(2)-x(3)*tan(x(7))-d.V;x(5)-x(3)*tan(x(7));x(10)];
  u=[F;p.BP*d.V-d.Kl*lon];
 end
 function dx=rhs(~,x),dx=model_rhs(0,x,control(x),p);end
 function [value,terminal,direction]=guard(~,x)
  value=[deg2rad(85)-abs(x(7));deg2rad(85)-abs(x(10))];terminal=[1;1];direction=[-1;-1];
 end
end
