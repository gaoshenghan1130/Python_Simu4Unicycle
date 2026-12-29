function tune_full_lqr
repo='/Users/gaoshenghan/Desktop/Matlab_Simu4Unicycle';out=fileparts(mfilename('fullpath'));root=fullfile(repo,'MATLAB/Full');addpath(root,fullfile(root,'model'),fullfile(root,'analysis/feedforward'),fullfile(root,'analysis/eigenline'));
s=load(fullfile(repo,'Report/ME490/Fall_2026/presentation/MATLAB_Figures/Final_Controller/final_controller.mat'));d=s.report.cases{1}.design;cfg=s.report.cases{1}.config;cfg.rod_stop=.075;cfg.force_limit=27.5;cfg.torque_limit=15;x0=s.report.cases{1}.runs.forward.X(1,:)';
Ac=d.T'*d.Al*d.T;Bc=d.T'*d.Bl;best=Inf;bestK=[];bestQ=[];rng(1490);scan=[];
qs=[log10(diag(d.T'*diag(cfg.Q_balance)*d.T)/cfg.rho_force)';-2+9*rand(130,4)];
for j=1:size(qs,1),[v,K,met]=cost(qs(j,:));scan=[scan;qs(j,:) v met];if v<best,best=v;bestK=K;bestQ=qs(j,:);end;end
xx=fminsearch(@cost,bestQ,optimset('Display','off','MaxIter',70,'MaxFunEvals',120,'TolX',1e-3,'TolFun',1e-4));[v,K]=cost(xx);if v<best,best=v;bestK=K;bestQ=xx;end
methods={'Pure LQR (min-overshoot tune)','Original equilibrium controller'};runs=cell(1,2);
for method=1:2
 [t,X,te,~,ie]=ode45(@(~,x)model_rhs(0,x,control(x,method,bestK),d.p),0:.005:20,x0,odeset('RelTol',1e-9,'AbsTol',1e-11,'MaxStep',.005,'Events',@stop));
 U=zeros(numel(t),2);for j=1:numel(t),U(j,:)=control(X(j,:)',method,bestK)';end
 tail=t>=max(0,t(end)-2);rd=d.p.R*X(:,1)+X(:,4);completed=abs(t(end)-20)<1e-8;
 met=struct('method',methods{method},'completed',completed,'recovered',completed&&max(abs(rad2deg(X(tail,7))))<.1&&max(abs(X(tail,1)))<.01&&max(abs(rd(tail)))<.005,'peak_lean_deg',max(abs(rad2deg(X(:,7)))),'peak_rod_cm',100*max(abs(X(:,9))),'peak_force_N',max(abs(U(:,1))),'final_lean_deg',rad2deg(X(end,7)),'final_yaw_rad_s',X(end,3)/cos(X(end,7)));
 runs{method}=struct('t',t,'X',X,'U',U,'event_time',te,'event_index',ie,'metrics',met);
end
metrics=struct2table([runs{1}.metrics runs{2}.metrics]);writetable(metrics,fullfile(out,'tuned_full_lqr_metrics.csv'));save(fullfile(out,'tuned_full_lqr_comparison.mat'),'runs','bestK','bestQ','d','cfg','x0','scan');fid=fopen(fullfile(out,'tuned_full_lqr_summary.json'),'w');fprintf(fid,'%s',jsonencode(struct('K',bestK,'Q4',10.^bestQ,'R',1,'metrics',table2struct(metrics),'objective','Minimize peak absolute lean; 12s tuning,20s tight-tolerance validation. Recovery/stroke constraints. Best found, not global optimum.')));fclose(fid);disp(metrics);
f=figure('Visible','off','Color','w','Position',[50 50 1350 590]);tiledlayout(1,2,'TileSpacing','compact','Padding','compact');cols=[0 .35 .7;.5 .06 .25];
for panel=1:2,nexttile;hold on;h=gobjects(2,1);for j=[2 1],rr=runs{j};if j==1,sty='--';else,sty='-';end;if panel==1,xx=rad2deg(rr.X(:,7));yy=100*rr.X(:,9);else,xx=rr.t;yy=rad2deg(rr.X(:,7));end;h(j)=plot(xx,yy,sty,'Color',cols(j,:),'LineWidth',2.7);end;grid on;if panel==1,xlabel('$\theta$ (deg)','Interpreter','latex');ylabel('$r$ (cm)','Interpreter','latex');legend(h,methods,'Location','best','FontSize',16);else,xlabel('Time (s)');ylabel('$\theta$ (deg)','Interpreter','latex');xlim([0 4]);end;end
set(findall(f,'Type','axes'),'FontName','Times New Roman','FontSize',21);exportgraphics(f,fullfile(out,'tuned_full_lqr_plot.png'),'Resolution',160);close(f);fprintf('DONE FULL\n');
 function [v,K,met]=cost(logq)
  q=10.^max(-10,min(12,logq));K=lqr(Ac,Bc,diag(q),1);
  [t,X]=ode45(@(~,x)model_rhs(0,x,control(x,1,K),d.p),0:.025:12,x0,odeset('RelTol',3e-6,'AbsTol',1e-8,'MaxStep',.035,'Events',@stop));
  pk=max(abs(rad2deg(X(:,7))));tail=t>=max(0,t(end)-2);rd=d.p.R*X(:,1)+X(:,4);done=abs(t(end)-12)<1e-8;err=max(abs(rad2deg(X(tail,7))));ok=done&&err<.1&&max(abs(X(tail,1)))<.01&&max(abs(rd(tail)))<.005;
  v=pk;if ~ok,v=1e3+100*(12-t(end))+pk+10*err;end;met=[pk 100*max(abs(X(:,9))) done];
 end
 function u=control(x,method,K)
  if method==1,lon=[x(2)-x(3)*tan(x(7))-d.V;x(5)-x(3)*tan(x(7));x(10)];u=[d.F_e-K*(d.T'*(x(d.idx)-d.ye));d.p.BP*d.V-d.Kl*lon];u=max(-[27.5;15],min([27.5;15],u));else,u=balance_feedforward_control(x,d,'state',cfg);end
 end
 function [v,term,dir]=stop(~,x),v=[.075-abs(x(9));pi/4-abs(x(7));pi/4-abs(x(10))];term=ones(3,1);dir=-ones(3,1);end
end
