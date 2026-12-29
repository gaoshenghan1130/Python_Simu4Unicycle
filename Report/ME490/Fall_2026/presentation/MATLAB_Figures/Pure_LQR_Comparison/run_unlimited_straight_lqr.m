function run_unlimited_straight_lqr(validate)
if nargin<1,validate=false;end
% Fixed straight operating point. No force, torque, or travel clipping.
repo='/Users/gaoshenghan/Desktop/Matlab_Simu4Unicycle';base=fileparts(mfilename('fullpath'));out=fullfile(base,'Unlimited_Straight');if validate==4,out=fullfile(out,'FullClose');elseif validate==3,out=fullfile(out,'FullBoundary');elseif validate==2,out=fullfile(out,'Boundary');elseif validate,out=fullfile(out,'Validation');end;if ~exist(out,'dir'),mkdir(out);end
s=load(fullfile(repo,'Report/ME490/Fall_2026/presentation/MATLAB_Figures/Tuned_Equilibrium/study.mat'));p=s.p;m=p.m_rod;R=p.R;g=p.g;C=s.C;eq=s.bestg;red=load(fullfile(base,'tuned_lqr_comparison.mat'));Kr=red.bestK;
root=fullfile(repo,'MATLAB/Full');addpath(root,fullfile(root,'model'),fullfile(root,'analysis/feedforward'),fullfile(root,'analysis/eigenline'));
f=load(fullfile(base,'tuned_full_lqr_comparison.mat'));d=f.d;cfg=f.cfg;Kf=f.bestK;cfg.force_limit=Inf;cfg.torque_limit=Inf;
% Remove the initial-state-dependent compatible target from BOTH designs.
d.theta_e=0;d.r_e=0;d.F_e=0;d.C0=0;d.omega_e=0;d.Omega_e=0;d.ye=zeros(5,1);
angles=[.5 2 5 10 20 30 45];if validate==4,angles=[8.5 9];elseif validate==3,angles=[.5:.5:8 10 15 20];elseif validate==2,angles=2:.5:5;elseif validate,angles=[2 5 10];end;runs=cell(2,numel(angles),2);rows=struct([]);
models=1:2;if validate>=3,models=2;elseif validate==2,models=1;end
for model=models
 for j=1:numel(angles)
  if model==1,x0=[deg2rad(angles(j));0;0;0];else,x0=zeros(12,1);x0(2)=d.V;x0(7)=deg2rad(angles(j));if validate>=3,x0(3)=-d.kappa*x0(7);end;end
  for method=1:2
   opts=odeset('RelTol',1e-7,'AbsTol',1e-9,'MaxStep',.02,'Events',@(t,x)stop(t,x,model));if validate,opts=odeset(opts,'RelTol',1e-9,'AbsTol',1e-11,'MaxStep',.005);end
   [t,X,te]=ode15s(@(t,x)rhs(t,x,model,method),[0 12],x0,opts);
   U=zeros(numel(t),1);for k=1:numel(t),u=control(X(k,:)',model,method);U(k)=u(1);end
   if model==1,it=1;ir=3;else,it=7;ir=9;end
   tail=t>max(0,t(end)-2);met=struct('model',model,'method',method,'theta0_deg',angles(j),'completed',t(end)>11.99,'peak_lean_deg',max(abs(rad2deg(X(:,it)))),'peak_rod_m',max(abs(X(:,ir))),'peak_force_N',max(abs(U)),'final_lean_deg',rad2deg(X(end,it)),'end_time',t(end),'settled_lean',t(end)>11.99&&max(abs(rad2deg(X(tail,it))))<.1);
   if isempty(rows),rows=met;else,rows(end+1)=met;end;runs{model,j,method}=struct('t',t,'X',X,'U',U,'event_time',te,'metrics',met);fprintf('model%d angle%g method%d peak%g end%g\n',model,angles(j),method,met.peak_lean_deg,t(end));
  end
 end
end
writetable(struct2table(rows),fullfile(out,'metrics.csv'));save(fullfile(out,'study.mat'),'runs','angles','Kr','Kf','d','cfg','eq','p','C');fid=fopen(fullfile(out,'summary.json'),'w');fprintf(fid,'%s',jsonencode(rows));fclose(fid);
 function dx=rhs(t,x,model,method)
  u=control(x,model,method);if model==2,dx=model_rhs(t,x,u,d.p);return;end
  th=x(1);w=x(2);r=x(3);rd=x(4);M=[m*(R^2+r^2)+p.m_W*R^2+p.m_B*(R+p.h)^2+p.I_b+p.I_w+p.I_rod,-m*R;-m*R,m];bb=[-2*m*r*rd*w+(m*R+p.m_W*R+p.m_B*(R+p.h))*g*sin(th)-m*g*r*cos(th);u+m*r*w^2-m*g*sin(th)];a=M\bb;dx=[w;a(1);rd;a(2)];
 end
 function u=control(x,model,method)
  if model==1
   if method==1,u=-Kr*x;else,u=m*g*sin(x(1))-eq(1)*(x(3)-C*tan(x(1)))-eq(2)*(x(4)-C/cos(x(1))^2*x(2))+eq(3)*x(1)+eq(4)*x(2);end
  else
   if method==1,u=[-Kf*(d.T'*x(d.idx));0];else,u=balance_feedforward_control(x,d,'state',cfg);end
   % Shared fixed straight longitudinal regulator; nominal drive torque only.
   u(2)=d.p.BP*d.V-d.Kl*[x(2)-d.V;x(5);x(10)];
  end
 end
 function [v,term,dir]=stop(~,x,model)
  % Stop near coordinate singularity for numerical integration only.
  if model==1,v=deg2rad(85)-abs(x(1));else,v=[deg2rad(85)-abs(x(7));deg2rad(85)-abs(x(10))];end
  term=ones(size(v));dir=-ones(size(v));
 end
end
