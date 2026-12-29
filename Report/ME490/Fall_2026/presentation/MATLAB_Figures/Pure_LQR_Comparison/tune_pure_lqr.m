function tune_pure_lqr
out=fileparts(mfilename('fullpath'));repo='/Users/gaoshenghan/Desktop/Matlab_Simu4Unicycle';addpath(fullfile(repo,'MATLAB/Lat/param'));
s=load(fullfile(repo,'Report/ME490/Fall_2026/presentation/MATLAB_Figures/Tuned_Equilibrium/study.mat'));p=s.p;m=p.m_rod;R=p.R;g=p.g;C=s.C;eq=s.bestg;
x0=[deg2rad(.5);0;0;0];Fmax=27.5;stroke=.075;A=s.A;B=s.B;
rng(490);best=Inf;bestK=[];bestQ=[];bestRu=[];scan=[];
% Overall scaling is redundant: sample Q/R directly, with R=1.
for k=1:600
 q=10.^([-1 -2 -1 -2]+rand(1,4).*[8 8 8 8]);
 [cost,K,met]=score(q);scan=[scan;q cost met]; %#ok<AGROW>
 if cost<best,best=cost;bestK=K;bestQ=q;bestRu=1;end
end
seed=log10(bestQ);xx=fminsearch(@objective,seed,optimset('Display','off','MaxIter',100,'MaxFunEvals',180,'TolX',1e-3,'TolFun',1e-5));
[cost,K]=score(10.^xx);if cost<best,best=cost;bestK=K;bestQ=10.^xx;end
% Validate chosen controllers with tighter tolerances; no more gain changes.
methods={'Pure LQR (min-overshoot tune)','Original equilibrium controller'};runs=cell(1,2);rows=struct([]);
for method=1:2
 [t,X,te,~,ie]=ode45(@(~,x)plant(x,force(x,method,bestK)),0:.005:20,x0,odeset('RelTol',1e-9,'AbsTol',1e-11,'MaxStep',.005,'Events',@stop));
 U=arrayfun(@(i)force(X(i,:)',method,bestK),(1:numel(t))');
 tail=t>=max(0,t(end)-2);completed=abs(t(end)-20)<1e-8;
 met=struct('method',methods{method},'completed',completed,'recovered',completed&&max(abs(rad2deg(X(tail,1))))<.1&&max(abs(X(tail,2)))<.01&&max(abs(X(tail,4)))<.005,'peak_lean_deg',max(abs(rad2deg(X(:,1)))),'peak_rod_cm',100*max(abs(X(:,3))),'peak_force_N',max(abs(U)),'end_time_s',t(end));
 runs{method}=struct('t',t,'X',X,'U',U,'event_time',te,'event_index',ie,'metrics',met);
end
metrics=struct2table([runs{1}.metrics runs{2}.metrics]);writetable(metrics,fullfile(out,'tuned_lqr_metrics.csv'));save(fullfile(out,'tuned_lqr_comparison.mat'),'runs','bestK','bestQ','bestRu','eq','x0','scan','Fmax','stroke');
fid=fopen(fullfile(out,'tuned_lqr_summary.json'),'w');fprintf(fid,'%s',jsonencode(struct('K',bestK,'Q',bestQ,'R',bestRu,'equilibrium_gains',eq,'theta0_deg',.5,'metrics',table2struct(metrics),'objective','Minimize peak absolute lean over 20s; failed recovery or stroke/lean crossing penalized. Best found, not a proven global optimum.')));fclose(fid);disp(metrics);disp(bestK);
% Only state space is used on the comparison slide, as requested.
cols=[0 .35 .7;.5 .06 .25];f=figure('Visible','off','Color','w','Position',[50 50 1300 600]);hold on;h=gobjects(1,2);
for j=[2 1],rr=runs{j};if j==1,sty='--';else,sty='-';end;h(j)=plot(rad2deg(rr.X(:,1)),100*rr.X(:,3),sty,'LineWidth',2.7,'Color',cols(j,:));end
xlabel('$\theta$ (deg)','Interpreter','latex');ylabel('$r$ (cm)','Interpreter','latex');legend(h,methods,'Location','best','FontSize',19);grid on;set(gca,'FontName','Times New Roman','FontSize',23);exportgraphics(f,fullfile(out,'tuned_lqr_state.png'),'Resolution',170);close(f);fprintf('DONE\n');
 function z=objective(logq),z=score(10.^max(-10,min(12,logq)));end
 function [val,K,met]=score(q)
  K=lqr(A,B,diag(q),1);
  [tt,XX]=ode45(@(~,x)plant(x,max(-Fmax,min(Fmax,-K*x))),0:.02:12,x0,odeset('RelTol',3e-6,'AbsTol',1e-8,'MaxStep',.03,'Events',@stop));
  pk=max(abs(rad2deg(XX(:,1))));rod=max(abs(XX(:,3)));tail=tt>=max(0,tt(end)-2);err=max(abs(rad2deg(XX(tail,1))));done=abs(tt(end)-12)<1e-8;ok=done&&err<.1&&max(abs(XX(tail,2)))<.01&&max(abs(XX(tail,4)))<.005;
  val=pk;if ~ok,val=1e3+100*(12-tt(end))+pk+10*err;end
  met=[pk rod err done];
 end
 function F=force(x,method,K)
  if method==1,F=-K*x;else,F=m*g*sin(x(1))-eq(1)*(x(3)-C*tan(x(1)))-eq(2)*(x(4)-C/cos(x(1))^2*x(2))+eq(3)*x(1)+eq(4)*x(2);end
  F=max(-Fmax,min(Fmax,F));
 end
 function dx=plant(x,F)
  th=x(1);w=x(2);r=x(3);rd=x(4);M=[m*(R^2+r^2)+p.m_W*R^2+p.m_B*(R+p.h)^2+p.I_b+p.I_w+p.I_rod,-m*R;-m*R,m];bb=[-2*m*r*rd*w+(m*R+p.m_W*R+p.m_B*(R+p.h))*g*sin(th)-m*g*r*cos(th);F+m*r*w^2-m*g*sin(th)];a=M\bb;dx=[w;a(1);rd;a(2)];
 end
 function [v,term,dir]=stop(~,x),v=[stroke-abs(x(3));pi/4-abs(x(1))];term=[1;1];dir=[-1;-1];end
end
