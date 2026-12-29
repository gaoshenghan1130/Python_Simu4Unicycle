function tune_equilibrium_controller
repo='/Users/gaoshenghan/Desktop/Matlab_Simu4Unicycle';addpath(fullfile(repo,'MATLAB/Lat/param'));p=LatParam();m=p.m_rod;R=p.R;g=p.g;C=(p.G+m*g*R)/(m*g);x0=[deg2rad(1);0;0;0];old=[800 40 20 5];Fmax=27.5;
A=zeros(4);B=zeros(4,1);eps=1e-20;for j=1:4,z=zeros(4,1);z(j)=1i*eps;A(:,j)=imag(plant(z,0))/eps;end;B=imag(plant(zeros(4,1),1i*eps))/eps;
Kold=[-(m*g+old(1)*C+old(3)),-(old(2)*C+old(4)),old(1),old(2)];fprintf('Baseline poles:\n');disp(eig(A-B*Kold));
best=Inf;rows=[];bestg=[];rng(490);
for k=1:220
 q=10.^([-1 -3 0 -3]+rand(1,4).*[6 5 6 5]);rho=10^(-3+5*rand);K=lqr(A,B,diag(q),rho);gg=[K(3),K(4),-K(1)-m*g-C*K(3),-K(2)-C*K(4)];
 [t,X]=ode45(@(~,x)closed(x,gg),0:.025:12,x0,odeset('RelTol',2e-6,'AbsTol',1e-8,'MaxStep',.04));
 U=forces(X,gg);pk=max(abs(X(:,1)));rod=max(abs(X(:,3)));tail=max(abs(X(t>10,1)));score=rad2deg(pk)+.12*trapz(t,abs(rad2deg(X(:,1))))+30*max(0,rod-.11)+50*rad2deg(tail);
 if rod>.11||tail>deg2rad(.03),score=score+100;end
 rows=[rows;gg rad2deg(pk) rod max(abs(U)) rad2deg(tail) score]; %#ok<AGROW>
 if score<best,best=score;bestg=gg;bestK=K;end
end
% Check a broader set of positive curve/origin gains beyond quadratic costs.
extra=[];tt=0:.025:12;
for j=1:6000
 gg=10.^([.3 .3 -2 -2]+rand(1,4).*[3.5 3 5 5]);KK=[-(m*g+gg(1)*C+gg(3)),-(gg(2)*C+gg(4)),gg(1),gg(2)];Ac=A-B*KK;[W,DD]=eig(Ac);lam=diag(DD);if max(real(lam))>-.1,continue;end
 ZZ=real(W*(exp(lam*tt).*(W\x0)));sc=rad2deg(max(abs(ZZ(1,:))))+.12*trapz(tt,abs(rad2deg(ZZ(1,:))));extra=[extra;gg sc]; %#ok<AGROW>
end
if ~isempty(extra)
 [~,ix]=sort(extra(:,5));
 for j=ix(1:min(60,numel(ix)))'
  gg=extra(j,1:4);[ta,Za]=ode45(@(~,x)closed(x,gg),0:.025:12,x0,odeset('RelTol',2e-6,'AbsTol',1e-8,'MaxStep',.04));ua=forces(Za,gg);pk=max(abs(Za(:,1)));rod=max(abs(Za(:,3)));tail=max(abs(Za(ta>10,1)));score=rad2deg(pk)+.12*trapz(ta,abs(rad2deg(Za(:,1))))+30*max(0,rod-.11)+50*rad2deg(tail);if rod>.11||tail>deg2rad(.03),score=score+100;end
  rows=[rows;gg rad2deg(pk) rod max(abs(ua)) rad2deg(tail) score]; %#ok<AGROW>
  if score<best,best=score;bestg=gg;bestK=[-(m*g+gg(1)*C+gg(3)),-(gg(2)*C+gg(4)),gg(1),gg(2)];end
 end
end
% Local nonlinear refinement around the best stabilizing positive gains.
xx=fminsearch(@gaincost,log(bestg),optimset('Display','off','MaxIter',70,'MaxFunEvals',120,'TolX',1e-3,'TolFun',1e-3));gg=exp(xx);[score,row]=gaincost(xx);if score<best,best=score;bestg=gg;bestK=[-(m*g+gg(1)*C+gg(3)),-(gg(2)*C+gg(4)),gg(1),gg(2)];rows=[rows;row];end
fprintf('Tuned gains [k1 d1 ktheta dtheta]:\n');disp(bestg);fprintf('Tuned poles:\n');disp(eig(A-B*bestK));
[t,X]=ode45(@(~,x)closed(x,bestg),0:.01:20,x0,odeset('RelTol',1e-9,'AbsTol',1e-11,'MaxStep',.005));[tb,Xb]=ode45(@(~,x)closed(x,old),0:.01:20,x0,odeset('RelTol',1e-9,'AbsTol',1e-11,'MaxStep',.005));U=forces(X,bestg);Ub=forces(Xb,old);
out=fullfile(repo,'Report/ME490/Fall_2026/presentation/MATLAB_Figures/Tuned_Equilibrium');if ~isfolder(out),mkdir(out);end;save(fullfile(out,'study.mat'),'t','X','tb','Xb','U','Ub','bestg','old','p','C','Fmax','rows','A','B','bestK');
metrics=table(["Baseline";"Tuned"],[max(abs(rad2deg(Xb(:,1))));max(abs(rad2deg(X(:,1))))],[max(abs(Xb(:,3)));max(abs(X(:,3)))],[max(abs(Ub));max(abs(U))],[rad2deg(Xb(end,1));rad2deg(X(end,1))],'VariableNames',{'case_name','peak_lean_deg','peak_rod_m','peak_force_N','final_lean_deg'});writetable(metrics,fullfile(out,'metrics.csv'));disp(metrics);writematrix(rows,fullfile(out,'gain_scan.csv'));
set(groot,'defaultFigureVisible','off','defaultAxesFontSize',18,'defaultAxesFontName','Times New Roman','defaultTextInterpreter','latex','defaultLegendInterpreter','latex');
f=figure('Color','w','Position',[100 100 1150 480]);tiledlayout(1,2,'TileSpacing','compact','Padding','compact');nexttile;plot(tb,rad2deg(Xb(:,1)),'--','Color',[.6 .6 .6],'LineWidth',1.7);hold on;plot(t,rad2deg(X(:,1)),'LineWidth',2.6);xlabel('Time (s)');ylabel('$\theta$ (deg)');legend('Before tuning','After tuning','Location','best');grid on;nexttile;plot(tb,100*Xb(:,3),'--','Color',[.6 .6 .6],'LineWidth',1.7);hold on;plot(t,100*X(:,3),'LineWidth',2.6);yline(11,'k:');yline(-11,'k:');xlabel('Time (s)');ylabel('$r$ (cm)');grid on;exportgraphics(f,fullfile(out,'time_comparison.png'),'Resolution',200);close(f);
f=figure('Color','w','Position',[100 100 1100 650]);th=linspace(min([X(:,1);Xb(:,1)])-.01,max([X(:,1);Xb(:,1)])+.01,500);plot(rad2deg(th),100*C*tan(th),'k--','LineWidth',2,'DisplayName','Equilibrium curve');hold on;plot(rad2deg(Xb(:,1)),100*Xb(:,3),'Color',[.7 .7 .7],'LineWidth',1.5,'DisplayName','Before tuning');plot(rad2deg(X(:,1)),100*X(:,3),'LineWidth',2.6,'DisplayName','After tuning');plot(1,0,'ko','MarkerFaceColor','k','DisplayName','Initial state');plot(rad2deg(X(end,1)),100*X(end,3),'p','MarkerSize',13,'MarkerFaceColor',[0 .447 .741],'DisplayName','Tuned endpoint');xlabel('$\theta$ (deg)');ylabel('$r$ (cm)');grid on;legend('Location','best');exportgraphics(f,fullfile(out,'state_space.png'),'Resolution',200);close(f);
f=figure('Color','w','Position',[100 100 1100 650]);plot(rad2deg(X(:,1)),100*X(:,3),'LineWidth',2.5);hold on;th=linspace(min(X(:,1))-.002,max(X(:,1))+.002,300);plot(rad2deg(th),100*C*tan(th),'k--','LineWidth',2);plot(1,0,'ko','MarkerFaceColor','k');plot(0,0,'p','MarkerSize',14,'MarkerFaceColor',[.85 .3 .1]);xlabel('$\theta$ (deg)');ylabel('$r$ (cm)');legend('Tuned trajectory','Equilibrium curve','Initial state','Target','Location','best');grid on;exportgraphics(f,fullfile(out,'state_space_tuned.png'),'Resolution',200);close(f);
 function [score,row]=gaincost(xx)
 gg=exp(xx);KK=[-(m*g+gg(1)*C+gg(3)),-(gg(2)*C+gg(4)),gg(1),gg(2)];if max(real(eig(A-B*KK)))>-.05,score=1e6;row=[];return;end
 [ta,Za]=ode45(@(~,x)closed(x,gg),0:.025:12,x0,odeset('RelTol',2e-6,'AbsTol',1e-8,'MaxStep',.04));ua=forces(Za,gg);pk=max(abs(Za(:,1)));rod=max(abs(Za(:,3)));tail=max(abs(Za(ta>10,1)));score=rad2deg(pk)+.12*trapz(ta,abs(rad2deg(Za(:,1))))+30*max(0,rod-.11)+50*rad2deg(tail);if rod>.11||tail>deg2rad(.03),score=score+100;end;row=[gg rad2deg(pk) rod max(abs(ua)) rad2deg(tail) score];
 end
 function u=forces(Z,gg)
 th=Z(:,1);w=Z(:,2);r=Z(:,3);rd=Z(:,4);u=m*g*sin(th)-gg(1)*(r-C*tan(th))-gg(2)*(rd-C./cos(th).^2.*w)+gg(3)*th+gg(4)*w;u=max(-Fmax,min(Fmax,u));
 end
 function dx=closed(z,gg),dx=plant(z,forces(z',gg));end
 function dz=plant(z,F)
 th=z(1);w=z(2);r=z(3);rd=z(4);M=[m*(R^2+r^2)+p.m_W*R^2+p.m_B*(R+p.h)^2+p.I_b+p.I_w+p.I_rod,-m*R;-m*R,m];bb=[-2*m*r*rd*w+(m*R+p.m_W*R+p.m_B*(R+p.h))*g*sin(th)-m*g*r*cos(th);F+m*r*w^2-m*g*sin(th)];a=M\bb;dz=[w;a(1);rd;a(2)];
 end
end
