function run_comparison
repo='/Users/gaoshenghan/Desktop/Matlab_Simu4Unicycle';out=fileparts(mfilename('fullpath'));
addpath(fullfile(repo,'MATLAB/Lat/param'));lat=LatParam();m=lat.m_rod;R=lat.R;g=lat.g;C=(lat.G+m*g*R)/(m*g);
A=zeros(4);B=zeros(4,1);for j=1:4,x=zeros(4,1);x(j)=1i*1e-20;A(:,j)=imag(reduced(x,0))/1e-20;end;B=imag(reduced(zeros(4,1),1i*1e-20))/1e-20;
% Bryson normalization: theta 5deg, rate1rad/s, rod75mm, rod speed0.5m/s.
Q=diag([1/deg2rad(5)^2,1,1/.075^2,1/.5^2]);Ru=1/27.5^2;K=lqr(A,B,Q,Ru);
% Nonlinear equilibrium law exactly matches -K*x at the upright origin.
gains=[K(3),K(4),-K(1)-m*g-C*K(3),-K(2)-C*K(4)];
assert(norm([-m*g-gains(1)*C-gains(3),-gains(2)*C-gains(4),gains(1),gains(2)]-K)<1e-8);
reduced_grid=unique([.1:.1:3 .51:.01:.65 4 5]);reduced_runs=cell(numel(reduced_grid),2);rows={};
for j=1:numel(reduced_grid)
 for method=1:2
  x0=[deg2rad(reduced_grid(j));0;0;0];
  [t,X,te,~,ie]=ode45(@(~,x)reduced(x,redforce(x,method)),0:.02:20,x0,odeset('RelTol',1e-7,'AbsTol',1e-9,'MaxStep',.025,'Events',@redstop));
  U=arrayfun(@(i)redforce(X(i,:)',method),(1:numel(t))');
  rr=pack(t,X,U,te,ie,1,3,2,4,method,'reduced',reduced_grid(j));
  reduced_runs{j,method}=rr;rows{end+1}=rr.metrics; %#ok<AGROW>
 end
 fprintf('Reduced theta0=%.2f complete\n',reduced_grid(j));
end
% Full-model baselines: ordinary LQR about a fixed compatible relative equilibrium,
% versus the existing saved nonlinear equilibrium-reference controller.
fullroot=fullfile(repo,'MATLAB/Full');addpath(fullroot,fullfile(fullroot,'config'),fullfile(fullroot,'model'),fullfile(fullroot,'analysis','feedforward'),fullfile(fullroot,'analysis','eigenline'));
s=load(fullfile(repo,'Report/ME490/Fall_2026/presentation/MATLAB_Figures/Final_Controller/final_controller.mat'));
seed=s.report.cases{1};cfg=seed.config;cfg.rod_stop=.075;cfg.force_limit=27.5;cfg.torque_limit=15;
full_grid=unique([.25:.25:3 1.525:.025:1.75 3.5 4 5]);full_runs=cell(numel(full_grid),2);
for j=1:numel(full_grid)
 x0=zeros(12,1);x0(2)=cfg.speed/seed.design.p.R;x0(7)=deg2rad(full_grid(j));
 d=seed.design;
 % Recompute both fixed targets for this IC; retain the saved geometric-controller gains.
 d.C0=x0(3)+d.kappa*x0(7);d.omega_e=d.C0;d.Omega_e=d.C0;d.theta_e=0;
 [d.r_e,d.F_e]=eigenline_reference(0,d.Omega_e,d);d.ye=[0;0;d.r_e;0;d.C0];
 % A genuine LQR gain from the same Q/R values on the controllable coordinates.
 [Kpure,~,~]=lqr(d.T'*d.Al*d.T,d.T'*d.Bl,d.T'*diag(cfg.Q_balance)*d.T,cfg.rho_force);
 for method=1:2
  [t,X,te,~,ie]=ode45(@(~,x)model_rhs(0,x,fullforce(x,method),d.p),0:.02:20,x0,odeset('RelTol',1e-7,'AbsTol',1e-9,'MaxStep',.025,'Events',@fullstop));
  U=zeros(numel(t),2);for k=1:numel(t),U(k,:)=fullforce(X(k,:)',method)';end
  rr=pack(t,X,U(:,1),te,ie,7,9,1,4,method,'full',full_grid(j));
  rr.metrics.final_yaw_rad_s=X(end,3)/cos(X(end,7));
  % Full recovery means steady upright rolling/turning, not necessarily yaw=0.
  tail=t>=max(0,t(end)-2);rd=d.p.R*X(:,1)+X(:,4);
  rr.metrics.recovered=rr.metrics.completed && max(abs(rad2deg(X(tail,7))))<.1 && max(abs(X(tail,1)))<.01 && max(abs(rd(tail)))<.005;
  full_runs{j,method}=rr;rows{end+1}=rr.metrics; %#ok<AGROW>
 end
 fprintf('Full theta0=%.2f complete\n',full_grid(j));
end
metrics=struct2table([rows{:}]);writetable(metrics,fullfile(out,'metrics.csv'));save(fullfile(out,'comparison.mat'),'reduced_grid','reduced_runs','full_grid','full_runs','K','gains','Q','Ru','cfg');
summary=struct();summary.reduced=boundary(reduced_grid,reduced_runs);summary.full=boundary(full_grid,full_runs);summary.reduced_K=K;summary.reduced_equilibrium_gains=gains;
fid=fopen(fullfile(out,'summary.json'),'w');fprintf(fid,'%s',jsonencode(summary));fclose(fid);disp(summary);
plotpair(reduced_runs,find(reduced_grid==.5,1),'reduced');plotpair(full_runs,find(full_grid==1.5,1),'full');
plotgrid;fprintf('DONE\n');
 function F=redforce(x,method)
  if method==1,F=-K*x;else,th=x(1);w=x(2);r=x(3);rd=x(4);F=m*g*sin(th)-gains(1)*(r-C*tan(th))-gains(2)*(rd-C/cos(th)^2*w)+gains(3)*th+gains(4)*w;end
  F=max(-27.5,min(27.5,F));
 end
 function dz=reduced(x,F)
  th=x(1);w=x(2);r=x(3);rd=x(4);M=[m*(R^2+r^2)+lat.m_W*R^2+lat.m_B*(R+lat.h)^2+lat.I_b+lat.I_w+lat.I_rod,-m*R;-m*R,m];bb=[-2*m*r*rd*w+(m*R+lat.m_W*R+lat.m_B*(R+lat.h))*g*sin(th)-m*g*r*cos(th);F+m*r*w^2-m*g*sin(th)];acc=M\bb;dz=[w;acc(1);rd;acc(2)];
 end
 function u=fullforce(x,method)
  if method==1
   f=d.F_e-Kpure*(d.T'*(x(d.idx)-d.ye));lon=[x(2)-x(3)*tan(x(7))-d.V;x(5)-x(3)*tan(x(7));x(10)];u=[f;d.p.BP*d.V-d.Kl*lon];u=max(-[27.5;15],min([27.5;15],u));
  else,u=balance_feedforward_control(x,d,'state',cfg);end
 end
 function [v,term,dir]=redstop(~,x),v=[.075-abs(x(3));pi/4-abs(x(1))];term=[1;1];dir=[-1;-1];end
 function [v,term,dir]=fullstop(~,x),v=[.075-abs(x(9));pi/4-abs(x(7));pi/4-abs(x(10))];term=ones(3,1);dir=-ones(3,1);end
 function rr=pack(t,X,U,te,ie,itheta,ir,iw,ird,method,model,theta0)
  tail=t>=max(0,t(end)-2);met=struct('model',string(model),'method',string(methodname(method)),'theta0_deg',theta0,'completed',abs(t(end)-20)<1e-8,'recovered',false,'end_time_s',t(end),'peak_lean_deg',max(abs(rad2deg(X(:,itheta)))),'peak_rod_cm',100*max(abs(X(:,ir))),'peak_force_N',max(abs(U)),'final_lean_deg',rad2deg(X(end,itheta)),'final_yaw_rad_s',NaN);
  met.recovered=met.completed && max(abs(rad2deg(X(tail,itheta))))<.1 && max(abs(X(tail,iw)))<.01 && max(abs(X(tail,ird)))<.005;
  rr=struct('t',t,'X',X,'U',U,'event_time',te,'event_index',ie,'metrics',met);
 end
 function n=methodname(meth),if meth==1,n='Pure LQR';else,n='Equilibrium control';end,end
 function b=boundary(angle_grid,runs)
  b=struct();for meth=1:2,pass=cellfun(@(x)x.metrics.recovered,runs(:,meth));ix=find(~pass,1);if isempty(ix),cap=max(angle_grid);elseif ix==1,cap=0;else,cap=angle_grid(ix-1);end;b.(sprintf('method%d',meth))=struct('contiguous_tested_lean_deg',cap,'tested_successes',angle_grid(pass),'tested_failures',angle_grid(~pass));end
 end
 function plotpair(runs,idx,label)
  if isempty(idx),return;end
  if strcmp(label,'reduced'),ti=1;ri=3;else,ti=7;ri=9;end
  cols=[0 .35 .7;.5 .06 .25];f=figure('Visible','off','Color','w','Position',[50 50 1420 850]);tiledlayout(2,2,'TileSpacing','compact','Padding','compact');
  nexttile;hold on;for k=1:2,rr=runs{idx,k};plot(rr.t,rad2deg(rr.X(:,ti)),'LineWidth',2.3,'Color',cols(k,:),'DisplayName',methodname(k));end;grid on;xlabel('Time (s)');ylabel('$\theta$ (deg)','Interpreter','latex');legend('Location','best','FontSize',14);
  nexttile;hold on;for k=1:2,rr=runs{idx,k};plot(rr.t,100*rr.X(:,ri),'LineWidth',2.3,'Color',cols(k,:));end;yline(7.5,'k:');yline(-7.5,'k:');grid on;xlabel('Time (s)');ylabel('$r$ (cm)','Interpreter','latex');
  nexttile;hold on;for k=1:2,rr=runs{idx,k};plot(rad2deg(rr.X(:,ti)),100*rr.X(:,ri),'LineWidth',2.3,'Color',cols(k,:));end;yline(7.5,'k:');yline(-7.5,'k:');grid on;xlabel('$\theta$ (deg)','Interpreter','latex');ylabel('$r$ (cm)','Interpreter','latex');
  nexttile;hold on;for k=1:2,rr=runs{idx,k};plot(rr.t,rr.U,'LineWidth',2.1,'Color',cols(k,:));end;grid on;xlabel('Time (s)');ylabel('$F$ (N)','Interpreter','latex');
  set(findall(f,'Type','axes'),'FontName','Times New Roman','FontSize',18);exportgraphics(f,fullfile(out,[label '_comparison.png']),'Resolution',150);close(f);
 end
 function plotgrid
  f=figure('Visible','off','Color','w','Position',[50 50 1400 520]);tiledlayout(1,2,'TileSpacing','compact','Padding','compact');
  for ii=1:2
   nexttile;hold on;if ii==1,angle_grid=reduced_grid;runs=reduced_runs;label='Reduced nonlinear plant';else,angle_grid=full_grid;runs=full_runs;label='Full nonlinear plant';end
   for meth=1:2,ok=cellfun(@(x)x.metrics.recovered,runs(:,meth));scatter(angle_grid(ok),meth*ones(1,sum(ok)),65,[.1 .5 .3],'filled','o');scatter(angle_grid(~ok),meth*ones(1,sum(~ok)),70,[.75 .15 .2],'x','LineWidth',1.8);end
   yticks([1 2]);yticklabels({'Pure LQR','Equilibrium'});ylim([.5 2.5]);xlabel('Initial lean (deg)');title(label,'FontWeight','normal');grid on;
  end
  set(findall(f,'Type','axes'),'FontName','Times New Roman','FontSize',18);exportgraphics(f,fullfile(out,'recovery_sweep.png'),'Resolution',160);close(f);
 end
end
