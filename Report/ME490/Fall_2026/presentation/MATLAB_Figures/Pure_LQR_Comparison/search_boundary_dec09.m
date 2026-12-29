function search_boundary_dec09
base=fileparts(mfilename('fullpath'));out=fullfile(base,'Boundary_Dec09');if ~exist(out,'dir'),mkdir(out);end;s=load(fullfile(base,'Plain_Full_LQR','study.mat'));p=s.d.p;xe=zeros(12,1);xe(2)=s.d.V;found=false;rows=[];rr={};
% Both controllers retain their original gains, inputs and full nonlinear plant.
for factor=[1 .5 1.5 2 -.5 -1 0]
 for angle=[2 4 6 8 10 12 15 20 25 30 40]
  x0=xe;x0(7)=deg2rad(angle);x0(9)=factor*eigenline_reference(x0(7),0,s.d);x0(4)=0;
  [eq,met2]=sim(x0,2);if ~met2(2),fprintf('EQ fail th%g fac%g\n',angle,factor);continue;end
  [lq,met1]=sim(x0,1);rows=[rows;angle factor met1 met2];fprintf('BOTH th%g fac%g LQRend%.3g peak%.3g EQend%.3g tail%.3g\n',angle,factor,met1(1),met1(3),met2(1),met2(4));
  if met1(1)<11.99&&met1(3)>84
   found=true;rr={lq,eq};save(fullfile(out,'candidate.mat'),'rr','x0','angle','factor','s','met1','met2');disp('FOUND');disp(x0');break;
  end
 end
 if found,break;end
end
writematrix(rows,fullfile(out,'search.csv'));save(fullfile(out,'search.mat'),'rows','found');
 function [r,met]=sim(x0,m)
  try
   [t,X]=ode15s(@(t,x)model_rhs(t,x,ctrl(x,m),p),[0 12],x0,odeset('RelTol',2e-7,'AbsTol',2e-9,'MaxStep',.04,'Events',@stop));
   tail=t>max(0,t(end)-2);peak=max(max(abs(rad2deg(X(:,[7 10])))));endlean=max(abs(rad2deg(X(tail,7))));stable=t(end)>11.99&&endlean<.15&&max(abs(X(tail,1)))<.015&&max(abs(p.R*X(tail,1)+X(tail,4)))<.01;met=[t(end),stable,peak,endlean];r=struct('t',t,'X',X);
  catch err,met=[0 0 0 Inf];r=[];fprintf('SIM ERROR %s\n',err.identifier);end
 end
 function u=ctrl(x,m)
  if m==1,F=-s.bestK*s.S*(x-xe);else,uu=balance_feedforward_control(x,s.d,'state',s.cfg);F=uu(1);end;u=[F;p.BP*s.d.V-s.Kl*[x(2)-s.d.V;x(5);x(10)]];
 end
 function [v,term,dir]=stop(~,x),v=[deg2rad(85)-abs(x(7));deg2rad(85)-abs(x(10))];term=[1;1];dir=[-1;-1];end
end
