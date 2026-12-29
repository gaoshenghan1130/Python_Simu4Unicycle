function run_plain_full_lqr
% Ordinary four-state balance LQR. No invariant coordinates or yaw feedback.
repo='/Users/gaoshenghan/Desktop/Matlab_Simu4Unicycle';base=fileparts(mfilename('fullpath'));out=fullfile(base,'Plain_Full_LQR');if ~exist(out,'dir'),mkdir(out);end
root=fullfile(repo,'MATLAB/Full');addpath(root,fullfile(root,'model'),fullfile(root,'analysis/feedforward'),fullfile(root,'analysis/eigenline'));
f=load(fullfile(base,'tuned_full_lqr_comparison.mat'));d=f.d;cfg=f.cfg;p=d.p;V=cfg.speed/p.R;xe=zeros(12,1);xe(2)=V;ue=[0;p.BP*V];
A=zeros(12);B=zeros(12,2);h=1e-20;for j=1:12,xx=xe;xx(j)=xx(j)+1i*h;A(:,j)=imag(model_rhs(0,xx,ue,p))/h;end;for j=1:2,uu=ue;uu(j)=uu(j)+1i*h;B(:,j)=imag(model_rhs(0,xe,uu,p))/h;end
% z=[theta;theta_dot;r;r_dot]. Hold omitted states at nominal for design.
S=zeros(4,12);S(1,7)=1;S(2,1)=1;S(3,9)=1;S(4,1)=p.R;S(4,4)=1;
P=zeros(12,4);P(7,1)=1;P(1,2)=1;P(9,3)=1;P(4,2)=-p.R;P(4,4)=1;
assert(norm(S*P-eye(4),'fro')<1e-12);A4=S*A*P;B4=S*B(:,1);assert(rank(ctrb(A4,B4))==4);
Kl=lqr(A([2 5 10],[2 5 10]),B([2 5 10],2),diag(cfg.Q_long),cfg.rho_long);
% Fresh Q/R search on ordinary four-state LQR, with unlimited full plant.
rng(4904);best=Inf;bestK=[];bestq=[];scan=[];
qs=[log10([1e4 1e2 1e4 1e2]);-1+7*rand(65,4)];
for j=1:size(qs,1),[val,K,met]=cost(qs(j,:));scan=[scan;qs(j,:) val met];if val<best,best=val;bestK=K;bestq=qs(j,:);end;end
qq=fminsearch(@cost,bestq,optimset('Display','off','MaxIter',55,'MaxFunEvals',100,'TolX',1e-3));[val,K]=cost(qq);if val<best,best=val;bestK=K;bestq=max(-8,min(11,qq));end
fprintf('PLAIN K: ');disp(bestK);angles=[.5:.5:10 12 15 20];runs=cell(numel(angles),2);rows=struct([]);
% Equilibrium controller unchanged, with fixed offsets at straight.
d.theta_e=0;d.r_e=0;d.F_e=0;d.C0=0;d.omega_e=0;d.Omega_e=0;d.ye=zeros(5,1);cfg.force_limit=Inf;cfg.torque_limit=Inf;
for j=1:numel(angles),x0=xe;x0(7)=deg2rad(angles(j));for method=1:2
 [t,X]=ode15s(@(t,x)model_rhs(t,x,control(x,method,bestK),p),[0 15],x0,odeset('RelTol',1e-8,'AbsTol',1e-10,'MaxStep',.01,'Events',@stop));
 U=zeros(numel(t),2);for k=1:numel(t),U(k,:)=control(X(k,:)',method,bestK)';end;tail=t>max(0,t(end)-2);met=struct('method',method,'theta0_deg',angles(j),'completed',t(end)>14.99,'peak_lean_deg',max(abs(rad2deg(X(:,7)))),'peak_rod_m',max(abs(X(:,9))),'peak_force_N',max(abs(U(:,1))),'final_lean_deg',rad2deg(X(end,7)),'tail_lean_span_deg',max(rad2deg(X(tail,7)))-min(rad2deg(X(tail,7))),'end_time',t(end),'settled_lean',t(end)>14.99&&max(abs(rad2deg(X(tail,7))))<.1);
 if isempty(rows),rows=met;else,rows(end+1)=met;end;runs{j,method}=struct('t',t,'X',X,'U',U,'metrics',met);fprintf('theta%g method%d peak%g final%g end%g\n',angles(j),method,met.peak_lean_deg,met.final_lean_deg,t(end));
end;end
writetable(struct2table(rows),fullfile(out,'metrics.csv'));save(fullfile(out,'study.mat'),'runs','angles','bestK','bestq','S','P','A','B','A4','B4','Kl','d','cfg','scan');fid=fopen(fullfile(out,'design.json'),'w');fprintf(fid,'%s',jsonencode(struct('K',bestK,'Q',10.^bestq,'R',1,'state_order',{{'theta','theta_dot','r','r_dot'}},'design','Straight linearization, yaw omitted from feedback, no invariant transformation or initial yaw adjustment','tuning','Fresh unconstrained minimum-peak-lean search, theta0=.5deg, full nonlinear plant; domain-exit penalty only, no requirement to eliminate residual lean')));fclose(fid);
 function [v,K,met]=cost(q)
  q=max(-8,min(11,q));K=lqr(A4,B4,diag(10.^q),1);x0=xe;x0(7)=deg2rad(.5);
  [t,X]=ode15s(@(t,x)model_rhs(t,x,control(x,1,K),p),[0 10],x0,odeset('RelTol',3e-6,'AbsTol',1e-8,'MaxStep',.04,'Events',@stop));
  peak=max(abs(rad2deg(X(:,7))));tail=t>max(0,t(end)-2);err=max(abs(rad2deg(X(tail,7))));rd=p.R*X(:,1)+X(:,4);ok=t(end)>9.99&&err<.1&&max(abs(X(tail,1)))<.01&&max(abs(rd(tail)))<.005;
  v=peak;if t(end)<9.99,v=1000+100*(10-t(end))+peak;end;met=[peak err ok];
 end
 function u=control(x,method,K)
  if method==1,F=-K*S*(x-xe);else,uu=balance_feedforward_control(x,d,'state',cfg);F=uu(1);end
  u=[F;ue(2)-Kl*[x(2)-V;x(5);x(10)]];
 end
 function [v,term,dir]=stop(~,x),v=[deg2rad(85)-abs(x(7));deg2rad(85)-abs(x(10))];term=[1;1];dir=[-1;-1];end
end
