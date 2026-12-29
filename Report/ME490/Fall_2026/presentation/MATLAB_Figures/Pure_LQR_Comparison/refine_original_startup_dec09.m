function refine_original_startup_dec09
base=fileparts(mfilename('fullpath'));out=fullfile(base,'Original_Startup_Refined_Dec09');if ~exist(out,'dir'),mkdir(out);end
repo='/Users/gaoshenghan/Desktop/Matlab_Simu4Unicycle';red=load(fullfile(base,'tuned_lqr_comparison.mat'));q=load(fullfile(repo,'Report/ME490/Fall_2026/presentation/MATLAB_Figures/Tuned_Equilibrium/study.mat'));f=load(fullfile(base,'Plain_Full_LQR','study.mat'));Kr=red.bestK;eq=q.bestg;par=q.p;m=par.m_rod;R=par.R;g=par.g;C=q.C;d=f.d;d.theta_e=0;d.r_e=0;d.F_e=0;d.C0=0;d.ye=zeros(5,1);cfg=f.cfg;cfg.force_limit=Inf;cfg.torque_limit=Inf;p=d.p;rows=[];brackets=[];
fprintf('Original physical K [theta theta_dot r r_dot]: ');disp(Kr);fprintf('FULL INITIAL STATES ZERO EXCEPT THETA; SPEED REFERENCE = 1.2 M/S\n');
for model=2:2
 for method=2:2
  lo=NaN;hi=NaN;last=NaN;
  for angle=[.001 .005 .01 .015 .02 .025 .03]
   [~,met]=sim(angle,model,method);rows=[rows;model method angle met];fprintf('COARSE model%d method%d th%.4f recovered%d end%.3f lean%.6g\n',model,method,angle,met(1:3));if met(1),last=angle;elseif isfinite(last),lo=last;hi=angle;break;end
  end
  if isfinite(lo)
   while hi-lo>.0001,angle=(lo+hi)/2;[~,met]=sim(angle,model,method);rows=[rows;model method angle met];fprintf('REFINE model%d method%d th%.5f recovered%d end%.3f lean%.6g\n',model,method,angle,met(1:3));if met(1),lo=angle;else,hi=angle;end;end
  end
  brackets=[brackets;model method lo hi];writematrix(rows,fullfile(out,'scan.csv'));writematrix(brackets,fullfile(out,'boundaries.csv'));save(fullfile(out,'progress.mat'),'rows','brackets','Kr','eq','d','cfg','q');
 end
end
% The original adjacent reduced-model pair, plus an adjacent full-model pair.
runs=cell(2,2,2);pairs=[3 3.5;NaN NaN];b=brackets(brackets(:,1)==2&brackets(:,2)==1,:);if ~isempty(b)&&isfinite(b(3)),pairs(2,:)=[floor(b(3)*2)/2 floor(b(3)*2)/2+.5];end
for model=2:2,for k=1:2,if ~isfinite(pairs(model,k)),continue;end;for method=2:2,[r,~]=sim(pairs(model,k),model,method);runs{model,k,method}=r;end;end;end
save(fullfile(out,'study.mat'),'runs','pairs','rows','brackets','Kr','eq','d','cfg','q');disp(brackets);
 function [r,met]=sim(angle,model,method)
  if model==1,x0=[deg2rad(angle);0;0;0];else,x0=zeros(12,1);x0(7)=deg2rad(angle);end
  try
   [t,X]=ode15s(@(t,x)rhs(x,model,method),[0 30],x0,odeset('RelTol',1e-10,'AbsTol',1e-12,'MaxStep',.01,'Events',@(t,x)stop(x,model)));tail=t>max(0,t(end)-5);if model==1,lean=X(:,1);rate=X(:,2);rd=X(:,4);else,lean=X(:,7);rate=X(:,1);rd=p.R*X(:,1)+X(:,4);end;err=max(abs(rad2deg(lean(tail))));ok=t(end)>29.99&&err<.1&&max(abs(rate(tail)))<.01&&max(abs(rd(tail)))<.005;met=[ok t(end) err max(abs(rad2deg(lean)))];r=struct('t',t,'X',X,'metrics',met,'angle',angle);
  catch err,met=[0 0 NaN NaN];r=[];fprintf('ERROR %s: %s\n',err.identifier,err.message);end
 end
 function dx=rhs(x,model,method)
  if model==1
   if method==1,F=-Kr*x;else,F=m*g*sin(x(1))-eq(1)*(x(3)-C*tan(x(1)))-eq(2)*(x(4)-C/cos(x(1))^2*x(2))+eq(3)*x(1)+eq(4)*x(2);end
   th=x(1);w=x(2);r=x(3);rd=x(4);M=[m*(R^2+r^2)+par.m_W*R^2+par.m_B*(R+par.h)^2+par.I_b+par.I_w+par.I_rod,-m*R;-m*R,m];bb=[-2*m*r*rd*w+(m*R+par.m_W*R+par.m_B*(R+par.h))*g*sin(th)-m*g*r*cos(th);F+m*r*w^2-m*g*sin(th)];a=M\bb;dx=[w;a(1);rd;a(2)];
  else
   if method==1,F=-Kr*[x(7);x(1);x(9);p.R*x(1)+x(4)];else,u=balance_feedforward_control(x,d,'state',cfg);F=u(1);end;u=[F;p.BP*d.V-f.Kl*[x(2)-d.V;x(5);x(10)]];dx=model_rhs(0,x,u,p);
  end
 end
 function [v,term,dir]=stop(x,model),if model==1,v=deg2rad(85)-abs(x(1));else,v=[deg2rad(85)-abs(x(7));deg2rad(85)-abs(x(10))];end;term=ones(size(v));dir=-ones(size(v));end
end
